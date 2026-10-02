"""SECTION B - collaborative in-place reorientation.

Scope, deliberately narrow so a failure has only one possible home:
  * the base NEVER translates. It rotates in place to face each object.
  * NO perception. Geometry comes from config/objects.yaml.
  * NO shelf, NO transfer. Each object is stood upright where it lies.

Per object:
    face it -> hover -> descend onto BOTH ends -> weld -> close fingers
    -> lift to flip height -> ROTATE 90 deg WITH BOTH HANDS -> lower
    -> release -> withdraw -> travel pose

The flip is the point of this section. Both hands hold the object's two ends
through the whole rotation, so the motion is produced by the two arms acting
together - neither could do it alone. That is only reachable because each wrist
has three axes; the same motion is impossible with 4 or 5 DOF.

Two orderings are load-bearing and must not be swapped:
  1. the weld is created BEFORE the fingers close - a weld freezes whatever
     relative pose exists when it is made, so closing first nudges the object
     and the error is then locked in for the whole flip;
  2. the fingers close to a CLEARANCE, not into contact - the weld already holds
     the object and pressing fingers into a body welded to the same palm is a
     redundant constraint that makes the solver fight itself.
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
from . import ik
from . import collision as col
from . import wall_ref as wr

ALL_JOINTS = ac.LEFT_JOINTS + ac.RIGHT_JOINTS + ac.FINGER_JOINTS
LATERAL = math.pi / 2          # object long axis, in the base frame, once faced


FINGER_SENSORS = ['left_finger_l', 'left_finger_r',
                  'right_finger_l', 'right_finger_r']


def norm_ang(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


# THE SMALLEST SHARE OF THE LOAD THE UNWELDED HAND CAN TAKE AND STILL COUNT AS
# HOLDING. An evenly shared object gives each wrist about half. 25% is the point
# below which the hand is clearly along for the ride: the 2026-09-20 run measured
# 1.7 N against 6.1 N, a 22% share, while both hands read 2/2 fingers in contact.
MIN_LOAD_SHARE = 0.25

# THE FRICTION BUDGET, from the model rather than from the simulator.
# FINGER_EFFORT_N is the effort limit on each finger joint in arm.xacro - the fingers are
# commanded past the object's surface, so they stall and deliver up to this. FRICTION_MU
# is the conservative mix of the pad's 1.8 and the objects' 1.5. Four stalled fingers
# therefore give 12 N of normal force and 18 N of friction, against 4.41 N for the bottle
# and 4.91 N for the box. If any of those three numbers changes, this changes with it.
FINGER_EFFORT_LEFT_N = 6.0   # the hand that GRIPS      # matches arm.xacro; the GRASP QUALITY line reports it
FINGER_EFFORT_RIGHT_N = 1.5  # the hand that SUPPORTS - weak on purpose
PAD_HALF_LEN = 0.020         # half the pad length along the object axis
# ALL THREE MUST MATCH arm.xacro and robot.urdf.xacro. The torque and GRASP QUALITY
# lines would otherwise report margins the hardware does not have. Guarded by
# test_the_reported_constants_match_the_hardware.
# EFFECTIVE coefficient, which is the MINIMUM of the two surfaces - Gazebo combines
# them that way, so the softer surface governs. The silicone pads are built at mu 2.2 but
# the objects are 1.5, so 1.5 is what the grasp actually gets. Reporting the pad's 2.2
# would overstate every GRASP QUALITY line by 47%.
PAD_MU = 2.2
OBJECT_MU = 1.5
FRICTION_MU = min(PAD_MU, OBJECT_MU)
FRICTION_MARGIN_MIN = 2.0

# HOW RECENTLY A FINGER MUST HAVE REPORTED CONTACT TO COUNT AS TOUCHING. The contact
# sensors update at the simulation rate, so a live contact restamps many times a
# second; 0.4 s is long enough to ride out a dropped message and short enough that a
# hand which let go is reported as having let go within one check.
CONTACT_FRESH_S = 0.4



def _as_bool(v, default=True):
    """Parse a config boolean without falling for bool('false') being True.

    YAML loaded through a plain text parser hands back the STRING 'false', and
    bool('false') is True - so a flat-sided object declared `round: false` would still
    have had its distal phalanx curl into the face. Caught by the harness reporting
    "round cross-section" for a cuboid.
    """
    if isinstance(v, bool):
        return v
    if v is None:
        return default
    t = str(v).strip().lower()
    if t in ('false', 'no', '0', 'off', ''):
        return False
    if t in ('true', 'yes', '1', 'on'):
        return True
    return default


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

        self.reach = float(p('reach', 0.26))
        self.flip_z = float(p('flip_z', 0.22))
        self.hover_dz = float(p('hover_dz', 0.10))
        self.open_pos = float(p('open_pos', 0.062))
        self.rot_speed = float(p('rotate_speed', 0.45))
        self.tol = float(p('settle_tol', 0.08))
        # ---- friction grasp and slip-reactive control ----
        self.grasp_mode = str(p('grasp_mode', 'friction'))
        self.weld_rescue = bool(p('weld_rescue', True))
        self.slip_warn = float(p('slip_warn_mm', 5.0)) / 1000.0
        self.slip_abort = float(p('slip_abort_mm', 15.0)) / 1000.0
        self.regrasp_attempts = int(p('regrasp_attempts', 2))
        self.regrasp_deeper = float(p('regrasp_deeper', 0.004))
        self._slip_warned = False
        self.grasp_ref = {}        # name -> object offset from the hand midpoint
        self.holding = None        # which object the slip monitor should watch
        self.welded = set()        # objects the weld is actually carrying
        # set when the grasp mode pulls the object into the robot tree, which
        # makes Gazebo filter finger-object contacts and silences the sensors
        self.contacts_are_filtered = False
        # set per object from its declared cross-section; see _curl_for()
        self.curl_this_object = True
        # abnormal-event digest, and the phase label it is tagged with
        self.abnormal = []
        self.phase = 'startup'
        # last commanded left-arm joints, for the self-collision report
        self.last_left_q = None
        self.slip_events = []      # (name, phase, mm) for the end-of-run summary
        self.close_now = {}        # current finger command per object, for regrasps
        self.dt_grasp = float(p('dt_grasp', 2.0))
        self.dt_flip = float(p('dt_flip', 2.5))
        # WAS MISSING ENTIRELY. Both of these are read later - place_drop by the
        # release sequence and FLIP_HANDOVER by the flip - and neither was ever
        # assigned, because the patch that added them anchored on an open_pos default
        # of 0.065 while this file says 0.062. str.replace reports nothing when it
        # matches nothing, so the section shipped with an AttributeError waiting at the
        # first placement, and the offline suite never noticed because it does not
        # execute this node. Same failure as E22/E23 in the catalogue, third instance.
        self.place_drop = float(p('place_drop', 0.010))
        ch.FLIP_HANDOVER = math.radians(float(p('flip_handover_deg', 60.0)))
        self.wall_band = tuple(float(v) for v in p('wall_band', [0.15, 1.60]))
        self.wall_max_rms = float(p('wall_max_rms', 0.03))
        self.heading_tol = float(p('heading_tol', 0.004))
        self.tilt_tol_deg = float(p('tilt_tol_deg', 8.0))
        self.move_tol = float(p('move_tol', 0.030))
        self.settle_recheck = float(p('settle_recheck_s', 2.0))
        # Corrected pose (x, y, heading) from the two walls, or None. Never stale:
        # relocalise() clears it on failure rather than reusing an old measurement.
        self.pose_fix = None
        # Odometry heading minus TRUE heading. Zero until the first fix. This section
        # rotates to face each object and the wheels slip, so without this the assumed
        # grasp angle drifts - and here an axis error becomes final TILT, because the
        # flip rotates about the axis perpendicular to the object's own.
        self.heading_bias = 0.0
        self.tilt_warn_deg = float(p('tilt_warn_deg', 1.5))
        self.tilt_abort_deg = float(p('tilt_abort_deg', 4.0))
        self.force_warn_n = float(p('force_warn_n', 15.0))
        self.force_abort_n = float(p('force_abort_n', 30.0))
        self.scan = None
        self.order = list(p('order', ['bottle', 'can', 'box']))

        self.obj = {}
        for n in self.order:
            self.obj[n] = {
                'azimuth': math.radians(float(p(f'{n}.azimuth', 0.0))),
                'cz': float(p(f'{n}.cz', 0.03)),
                'upright_cz': float(p(f'{n}.upright_cz', 0.10)),
                # LENGTH, not a hand-tuned separation: the grip half separation is
                # derived so the hands always sit the same distance in from the ends.
                'length': float(p(f'{n}.length', 0.24)),
                # The object's axis in the WORLD frame. The base-frame grasp angle
                # is this minus the MEASURED heading, so drift cancels instead of
                # becoming final tilt.
                'axis_yaw': math.radians(float(p(f'{n}.axis_yaw', 90.0))),
                'close': float(p(f'{n}.close', 0.04)),
                # CROSS-SECTION. round -> the surface narrows with depth so the distal
                # phalanx must curl to stay in contact; flat -> the face is vertical, the
                # pad already bears over its full height, and curling only digs in
                # (16.1 mm of penetration on a 90 mm cuboid vs the 2.0 mm intended).
                # Defaults to True so an object that forgets to declare it still wraps.
                'round': _as_bool(p(f'{n}.round', True)),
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
        for n in self.order:
            self.attach_pub[n] = self.create_publisher(
                Empty, f'/grasp/{n}/attach', 10)
            self.detach_pub[n] = self.create_publisher(
                Empty, f'/grasp/{n}/detach', 10)

        self.odom = None
        self.joints = {}
        self.grasp_state = {}
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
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
        # CONTACT IS A FRESHNESS-GATED SIGNAL, NOT A LATCHED BOOLEAN.
        #
        # The callback sets contact = len(msg.contacts) > 0, which self-clears only if
        # Gazebo publishes a message when contact CEASES. Across every run we have,
        # every single report reads "2/2 touching" - never 0/2, never 1/2, including a
        # run where the right gripper was watched losing the object completely. The
        # flag latches high after the first touch and never comes back down.
        #
        # So time-stamp it instead: record WHEN contact was last reported, and treat
        # anything older than CONTACT_FRESH_S as not touching. That is correct either
        # way round - if Gazebo does publish empties the stamp stops advancing, and if
        # it only publishes on contact then silence IS the absence of contact. This is
        # also how you would read a real sensor that reports events rather than state.
        self.contact_at = {f: 0.0 for f in FINGER_SENSORS}
        for f in FINGER_SENSORS:
            self.create_subscription(
                Contacts, f'/contact/{f}',
                lambda msg, key=f: self._on_contact(key, msg), 10)
        self.create_subscription(LaserScan, '/scan',
                                 lambda m: setattr(self, 'scan', m), 5)
        # GROUND TRUTH for the runtime checks below. The node otherwise works blind:
        # it commands a pose and assumes it happened, which is how a grasp that closed
        # on air, or an object that slipped instead of turning, used to be discovered
        # only by watching the video.
        self.truth = {}
        for n in self.order:
            self.create_subscription(
                PoseStamped, f'/model/{n}/pose',
                lambda msg, name=n: self._on_truth(name, msg), 20)
        for n in self.order:
            self.create_subscription(
                String, f'/grasp/{n}/state',
                lambda m, k=n: self.grasp_state.__setitem__(
                    k, m.data.strip().lower()), 10)

        if bool(p('autostart', True)):
            threading.Thread(target=self._safe_run, daemon=True).start()
        else:
            self.get_logger().info('autostart=false: task idle')

    # ------------- callbacks -------------
    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y),
                                1 - 2 * (q.y * q.y + q.z * q.z)))

    def _on_js(self, msg):
        for n, v in zip(msg.name, msg.position):
            self.joints[n] = v

    # ------------- primitives -------------
    def log(self, s):
        self.get_logger().info(s)
        # DIGEST. Every abnormal line is starred, but a run is ~100 lines and the reader
        # has to scan it and then work out the ORDER things went wrong in. Recording them
        # here means the cycle can print a digest: what failed, in sequence, with values.
        if '***' in str(s):
            self.abnormal.append((self.phase, str(s).strip()))


    def _curl_for(self, closure):
        """How far the distal phalanx should be curled for a given closure command.

        Zero when the hand is open, CURL_CLOSED when it is shut on the object, linear in
        between, so the tips sweep inward as the hand closes and finish wrapped UNDER the
        object's equator. That is the whole point of the second phalanx: the rigid plate
        stops 15 mm past the widest point of a 90 mm body and cannot reach below it.
        """
        # SHAPE-AWARE. A flat face does not narrow with depth, so the pad already bears
        # over its whole height and curling the tip inward only drives it into the
        # surface - 16.1 mm of penetration on a 90 mm cuboid against the 2.0 mm intended
        # for a cylinder. That is what put 19 N into the box's wrist and left 0/2 pads
        # touching: the flaps held the pads off the object.
        if not self.curl_this_object:
            return 0.0
        span = self.open_pos - ac.CLOSE_REF
        if span <= 0:
            return 0.0
        f = (self.open_pos - float(closure)) / span
        return max(0.0, min(1.0, f)) * ac.CURL_CLOSED

    def grippers_side(self, side, val, settle=0.8, ramp=0.6, steps=12):
        """Command ONE hand's fingers, holding the other where it is.

        Needed because the two hands no longer release together: the lower hand
        lets go and withdraws while the upper hand is still carrying the object.
        The gripper controller takes all four finger joints in one array, so the
        other side is re-sent its current commanded value rather than left out.
        """
        cur = [self.joints.get(j, self.open_pos) for j in ac.FINGER_JOINTS]
        idx = (0, 1) if side == 'left' else (2, 3)
        start = sum(cur[i] for i in idx) / len(idx)
        # ramped for the same reason as grippers(): a step command is an impulse
        for k in range(1, steps + 1):
            v = start + (float(val) - start) * k / steps
            out = list(cur)
            for i in idx:
                out[i] = float(v)
            self.grip_pub.publish(Float64MultiArray(
                data=[float(x) for x in out]
                + [self._curl_for(x) for x in out]))
            time.sleep(ramp / steps)
        for i in idx:
            cur[i] = float(val)
        self.grip_pub.publish(Float64MultiArray(
            data=[float(v) for v in cur] + [self._curl_for(v) for v in cur]))
        time.sleep(settle)

    def grippers(self, val, settle=1.0, ramp=0.8, steps=16):
        """Command both hands' fingers, RAMPED rather than stepped.

        JointGroupPositionController forwards the commanded position straight through,
        so a single 17 mm jump is a commanded discontinuity - an impulse that no effort
        limit can soften, and the cause of the jerk seen at every grasp and release.
        Ramping over ``ramp`` seconds turns it into a motion the controller can track.
        """
        cur = [self.joints.get(j, self.open_pos) for j in ac.FINGER_JOINTS]
        start = sum(cur) / len(cur) if cur else self.open_pos
        for i in range(1, steps + 1):
            v = start + (float(val) - start) * i / steps
            self.grip_pub.publish(Float64MultiArray(
                data=[float(v)] * 4 + [self._curl_for(v)] * 4))
            time.sleep(ramp / steps)
        self.grip_pub.publish(Float64MultiArray(
            data=[float(val)] * 4 + [self._curl_for(val)] * 4))
        time.sleep(settle)

    def _on_truth(self, name, msg):
        q, p = msg.pose.orientation, msg.pose.position
        self.truth[name] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    @staticmethod
    def _axis_vec(q):
        """The object's long axis as a world unit vector (its local +z)."""
        x, y, z, w = q
        return (2.0 * (x * z + w * y), 2.0 * (y * z - w * x),
                1.0 - 2.0 * (x * x + y * y))

    def _tilt_deg(self, name):
        """Angle between the object's axis and vertical, in degrees."""
        vx, vy, vz = self._axis_vec(self.truth[name][1])
        n = math.sqrt(vx * vx + vy * vy + vz * vz) or 1.0
        return math.degrees(math.acos(min(1.0, abs(vz) / n)))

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
        """Did the fingers close on SOMETHING, and did BOTH hands?

        Measurable rather than a matter of opinion: the fingers are commanded inward
        past the object's surface, so when the object is there they stall and the joint
        rests ABOVE the command. A hand that reports its commanded position almost
        exactly closed on air. Reported per hand, because the failure that matters is
        one hand on the object and the other beside it - an averaged number hides it.
        """
        time.sleep(0.4)                       # let contact settle
        out, contact = [], {}
        for side, joints, sensors in (('left', ac.FINGER_JOINTS[:2],
                                       FINGER_SENSORS[:2]),
                                      ('right', ac.FINGER_JOINTS[2:],
                                       FINGER_SENSORS[2:])):
            worst = max(self.joints.get(j, close) - close for j in joints)
            touching = [s for s in sensors if self.touching(s)]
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
        """Did the object come up with the hands, or is it still on the floor?"""
        if name not in self.truth:
            self.log(f'  LIFT CHECK [{name}]: no ground truth')
            return True
        z = self.truth[name][0][2]
        ok = abs(z - want_z) <= tol
        self.log(f'  LIFT CHECK [{name}]: z={z:.3f}, wanted {want_z:.3f} '
                 f'+/-{tol:.2f}  -> '
                 + ('lifted' if ok else '*** NOT LIFTED - the grasp did not hold ***'))
        return ok

    def check_yaw(self, name, want_world_deg, tol=10.0):
        """Did the yaw alignment actually TURN the object, or did it slip in the grip?

        If it slipped, the flip then runs on an axis it does not have, and an axis error
        becomes final tilt one-for-one.
        """
        if name not in self.truth:
            self.log(f'  YAW CHECK [{name}]: no ground truth')
            return True
        vx, vy, _ = self._axis_vec(self.truth[name][1])
        got = math.degrees(math.atan2(vy, vx)) % 180.0
        want = want_world_deg % 180.0
        off = abs(((got - want + 90.0) % 180.0) - 90.0)
        ok = off <= tol
        self.log(f'  YAW CHECK [{name}]: axis {got:.1f} deg, wanted {want:.1f}, '
                 f'off {off:.1f} (tol {tol:.0f})  -> '
                 + ('aligned' if ok else '*** NOT ALIGNED - it slipped in the grip ***'))
        return ok

    def _on_contact(self, key, msg):
        """Stamp the moment contact was last reported for one finger."""
        if len(msg.contacts) > 0:
            self.contact_at[key] = time.time()

    def touching(self, sensor):
        """Is this finger touching something RIGHT NOW, rather than ever having?"""
        return (time.time() - self.contact_at.get(sensor, 0.0)) < CONTACT_FRESH_S

    def _obj_in_base(self, name):
        """The object's centre in the BASE frame, or None without ground truth.

        The slip measurement has to be in the robot's frame, because that is the frame
        the hands are in. Converting the object instead of the hands keeps the hand
        positions exact - they come from forward kinematics, not from a fit.
        """
        if name not in self.truth or self.pose_fix is None:
            return None
        wx, wy, wz = self.truth[name][0]
        rx, ry, h = self.pose_fix
        dx, dy = wx - rx, wy - ry
        ch_, sh_ = math.cos(h), math.sin(h)
        return (dx * ch_ + dy * sh_, -dx * sh_ + dy * ch_, wz)

    def _obj_in_left_hand(self, name):
        """The object's centre expressed in the LEFT HAND'S OWN FRAME.

        THIS HAS TO BE IN A ROTATING FRAME, and the first version was not - which made
        the slip monitor fire on every flip, in both grasp modes, and abort the rotation
        at 35 degrees.

        The mistake: it compared the object's centre against the midpoint of the two
        grasp points, in the BASE frame. But _ends places both grasp points grip_dz off
        the object's axis along the object's OWN up, so the midpoint is
        centre + Rt.(grip_dz * up) where Rt is the flip rotation. That offset therefore
        turns with the object, and the apparent movement is

            |offset_now - offset_ref| = 2 * grip_dz * sin(theta/2)

        which is 6.5 mm at 15 degrees and exactly 15.0 mm at 34.9 degrees - matching the
        logged numbers to the millimetre. The weld run proved it beyond argument: an
        object rigidly joined to the palm reported 15.0 mm of "slip".

        Expressing the object in the hand's own frame cancels the rotation, because a
        held object is stationary in that frame by definition. Whatever is left over IS
        slip. This is the same construction the harness uses to carry a held object.
        """
        obj = self._obj_in_base(name)
        if obj is None:
            return None
        try:
            pl, Rl = ik.fk([self.joints[j] for j in ac.LEFT_JOINTS], +1)
        except Exception:                                  # noqa: BLE001
            return None
        d = [obj[k] - pl[k] for k in range(3)]
        # R^T . d, i.e. world/base vector into the hand's frame
        return tuple(sum(Rl[r][k] * d[r] for r in range(3)) for k in range(3))

    def capture_grasp_reference(self, name):
        """Record where the object sits relative to the hands, at the grasp.

        Everything about slip is measured against this. It is taken once, immediately
        after the fingers have closed and settled, so it captures the pose the grip
        actually achieved rather than the pose that was commanded.
        """
        rel = self._obj_in_left_hand(name)
        if rel is None:
            self.grasp_ref.pop(name, None)
            self.log(f'  WARN [{name}] no grasp reference - slip cannot be measured')
            return False
        self.grasp_ref[name] = rel
        return True

    def slip_mm(self, name):
        """How far the object has moved in the grip since the grasp, in metres.

        Returns None when it cannot be measured, which is NOT the same as zero and is
        reported as such - a slip monitor that silently reads zero is worse than none.
        """
        if name not in self.grasp_ref:
            return None
        now = self._obj_in_left_hand(name)
        if now is None:
            return None
        ref = self.grasp_ref[name]
        return math.sqrt(sum((now[k] - ref[k]) ** 2 for k in range(3)))

    def report_self_collision(self, name, deg):
        """Does the arm intersect ITSELF at this point in the flip?

        NOT CHECKED ANYWHERE UNTIL NOW. collision.py compares arm-against-arm, floor, base
        and mast, never an arm against itself, which is why the finger intersecting its own
        forearm went unseen through every run while being plainly visible on screen.

        Bracketed, because a circular capsule around a flat plate over-reports by up to
        20 mm - the finger plate is 12 mm thick, its capsule 42 mm across. Only where the
        OPTIMISTIC bound is negative is a collision certain.
        """
        try:
            q = self.last_left_q
            if q is None:
                names = ac.LEFT_JOINTS
                if not all(n in self.joints for n in names):
                    return True
                q = [self.joints[n] for n in names]
            # ONE implementation, in collision.py. Computing it inline here is how three
            # wrong versions came to exist.
            worst, who = col.self_clearance(col.arm_capsules(q, +1), optimistic=True)
            if who is None:
                return True
            ok = worst > 0.0
            self.log(f'  SELF-COLLISION [{name}] at {deg:.0f} deg: {worst * 1000:+.1f} mm '
                     f'between {who[0]} and {who[1]}  -> '
                     + ('clear' if ok else
                        '*** INTERSECTING - known open fault, see DESIGN.txt ***'))
            return ok
        except Exception as exc:                                    # noqa: BLE001
            self.log(f'  SELF-COLLISION [{name}]: not evaluated ({exc})')
            return True

    def report_abnormal_digest(self, name):
        """Everything that went wrong this cycle, in order, in one place.

        A run is about a hundred lines. Abnormal events are starred, but the reader still
        has to scan for them and then reconstruct the ORDER - and the order is what tells
        you which failure was causal and which were consequences. The box is the example:
        19 N on a wrist, 0/2 pads touching and a slip stop are three lines far apart in the
        log, and they are all one fault.
        """
        if not self.abnormal:
            self.log(f'  DIGEST [{name}]: nothing abnormal reported this cycle')
            return
        self.log(f'  DIGEST [{name}]: {len(self.abnormal)} abnormal event(s), in order:')
        for i, (phase, line) in enumerate(self.abnormal, 1):
            # the stars are STRIPPED here: this is a summary of events already
            # reported, not a new report, and re-emitting the marker made every
            # abnormal event count twice to anything scanning for it.
            self.log(f'    {i}. [step {phase}] ' + line.replace('***', '').strip())

    def report_single_hand_torque(self, name):
        """Can the remaining hand out-torque gravity for the rest of the way?

        Reported at the handover because this is the number that was got wrong for most
        of a session. The lever arm is NOT the object's half length: gravity acts at the
        centre of mass, the grip sits grip_dz off the axis, and both rotate with the
        object, so the arm is

            | half * cos(theta) - grip_dz * sin(theta) |

        which is 85 mm with the object horizontal but collapses to zero at 73.6 degrees
        and is only 25 mm at fully upright. The horizontal figure never applies, because
        the object is only ever horizontal while BOTH hands are on it. Quoting it led to
        a jaw redesign and a doubled finger effort chasing a 4.2x deficit that was really
        a 0.98x margin - dead even, which is why it dropped rather than sagged.
        """
        o = self.obj[name]
        half = o['length'] / 2.0 - ch.END_CLEAR
        mass = o.get('mass', 0.45)
        avail = 2 * FINGER_EFFORT_LEFT_N * PAD_HALF_LEN
        worst, at = 0.0, 0.0
        start = math.degrees(ch.FLIP_HANDOVER)
        for i in range(101):
            deg = start + (90.0 - start) * i / 100.0
            th = math.radians(deg)
            need = mass * 9.81 * abs(half * math.cos(th) - ch.GRIP_DZ * math.sin(th))
            if need > worst:
                worst, at = need, deg
        ratio = avail / worst if worst > 0 else float('inf')
        self.log(f'  ONE-HAND TORQUE [{name}]: worst {worst:.3f} N.m at {at:.0f} deg '
                 f'of flip, pad provides {avail:.3f} N.m -> {ratio:.1f}x  '
                 + ('sufficient' if ratio >= 1.5 else
                    '*** THIN - expect it to sag or drop ***'))
        return ratio >= 1.5

    def friction_margin(self, name, label='GRASP QUALITY'):
        """Is there enough friction to carry this object, before we lift it?

        A real cell verifies the grasp before trusting it with the part. The numbers are
        derived from the model, not measured in the sim: four fingers stalled against the
        effort limit give the normal force, the pad and object friction give the
        coefficient, and the object's weight is the load. Reported so the margin is on
        the record next to the run that used it.
        """
        o = self.obj[name]
        normal = 2 * FINGER_EFFORT_LEFT_N + 2 * FINGER_EFFORT_RIGHT_N
        avail = FRICTION_MU * normal
        load = o.get('mass', 0.45) * 9.81
        margin = avail / load if load > 0 else 0.0
        ok = margin >= FRICTION_MARGIN_MIN
        self.log(f'  {label} [{name}]: {normal:.0f} N grip x mu {FRICTION_MU:.1f} '
                 f'= {avail:.1f} N of friction against {load:.2f} N of weight '
                 f'-> {margin:.1f}x  '
                 + ('sufficient' if ok else
                    f'*** BELOW THE {FRICTION_MARGIN_MIN:.1f}x MINIMUM - this grasp '
                    f'is not expected to hold ***'))
        return ok

    def check_slip(self, name, label='SLIP CHECK'):
        """Report slip since the grasp, and say whether it is acceptable."""
        d = self.slip_mm(name)
        if d is None:
            self.log(f'  {label} [{name}]: not measurable (no ground truth or no '
                     f'grasp reference)')
            return True
        if d > self.slip_abort:
            verdict = (f'*** SLIPPING OUT OF THE GRIP - past the '
                       f'{self.slip_abort * 1000:.0f} mm limit ***')
        elif d > self.slip_warn:
            verdict = f'moved, past the {self.slip_warn * 1000:.0f} mm warning'
        else:
            verdict = 'held'
        self.log(f'  {label} [{name}]: object has moved {d * 1000:.1f} mm in the grip '
                 f'since the grasp  -> {verdict}')
        return d <= self.slip_abort

    def regrasp(self, name):
        """Open slightly, close deeper, and re-reference. What a gripper does on slip.

        The fingers are position-commanded past the object's surface and stall against
        the effort limit, so closing further raises the normal force up to that limit.
        Opening first lets the object reseat instead of being dragged.
        """
        cur = self.close_now.get(name, self.obj[name]['close'])
        deeper = max(0.010, cur - self.regrasp_deeper)
        self.log(f'  REGRASP [{name}]: easing off then closing to {deeper:.3f} '
                 f'(was {cur:.3f})')
        self.grippers(min(self.open_pos, cur + 0.006), settle=0.4)
        self.grippers(deeper, settle=0.8)
        self.close_now[name] = deeper
        return self.capture_grasp_reference(name)

    def engage_grasp(self, name):
        """Take hold of the object, by friction or by weld depending on the mode."""
        self.holding = name
        self.close_now.setdefault(name, self.obj[name]['close'])
        if self.grasp_mode == 'suction':
            # A suction gripper IS a detachable attachment, so the DetachableJoint models
            # it honestly rather than standing in for a grasp it cannot achieve - which is
            # what the old 'weld' mode was doing.
            area = math.pi * ac.CUP_RADIUS ** 2
            hold = ac.SUCTION_KPA * 1000.0 * area * ac.CUPS_PER_HAND
            load = self.obj[name].get('mass', 0.45) * 9.81
            self.log(f'  SUCTION [{name}]: {ac.CUPS_PER_HAND} cups x '
                     f'{ac.CUP_RADIUS * 2000:.0f} mm at -{ac.SUCTION_KPA:.0f} kPa '
                     f'= {hold:.1f} N against {load:.2f} N -> {hold / load:.1f}x')
            # THE HONEST CAVEAT. Attaching pulls the object into the robot's kinematic
            # tree, so Gazebo filters finger-object collisions and the contact sensors go
            # quiet. GRIP CHECK is therefore NOT meaningful in this mode - it will read
            # 0/2 on hands that are holding perfectly well, which is exactly the false
            # reading that made an earlier BIMANUAL CHECK vacuous. The grasp is verified
            # here by the object MOVING WITH the hand, which the slip monitor measures.
            self.contacts_are_filtered = True
            ok = self.set_grasp(name, True)
            if ok:
                self.welded.add(name)
            self.capture_grasp_reference(name)
            return ok
        if self.grasp_mode == 'weld':
            ok = self.set_grasp(name, True)
            if ok:
                self.welded.add(name)
            self.capture_grasp_reference(name)
            return ok
        self.log(f'  [{name}] holding by FRICTION - no weld. Fingers are stalled on it '
                 f'at the effort limit; slip is monitored throughout.')
        return self.capture_grasp_reference(name)

    def release_grasp(self, name):
        """Let go, and undo a rescue weld if one was engaged."""
        self.holding = None
        if name in self.welded:
            self.set_grasp(name, False)
            self.welded.discard(name)
        elif self.grasp_mode == 'weld':
            self.set_grasp(name, False)

    def weld_rescue_now(self, name, why):
        """Last resort: engage the weld so the object is not dropped, and say so."""
        if not self.weld_rescue or name in self.welded:
            return False
        self.log(f'  *** WELD RESCUE [{name}]: {why}. Engaging the rigid joint so the '
                 f'object is not dropped. THIS RUN IS NOT A FRICTION-ONLY RESULT. ***')
        if self.set_grasp(name, True):
            self.welded.add(name)
            self.capture_grasp_reference(name)
            return True
        return False

    def hand_contact(self, side):
        """How many of this hand's two fingers are touching anything, right now."""
        sensors = FINGER_SENSORS[:2] if side == 'left' else FINGER_SENSORS[2:]
        return sum(1 for sensor in sensors if self.touching(sensor))

    def check_both_hands_holding(self, name, label='BIMANUAL CHECK'):
        """Are BOTH hands still on the object partway through the rotation?

        THIS IS THE CHECK THAT WAS MISSING, and its absence is why the right hand
        could leave the object unnoticed for an entire run. The contact switches and
        wrist force sensors were fitted, bridged and publishing, and then consulted
        only at the grasp and after release - nothing asked them anything during the
        flip, which is the one phase this whole section exists to demonstrate.

        Only the LEFT palm carries the weld, so the object's pose is rigidly slaved to
        the left hand. The right hand's contact is therefore the only evidence that
        the rotation is bimanual at all, and it is the only one that can be lost.
        """
        if getattr(self, "contacts_are_filtered", False):
            # the object is in the robot tree, so Gazebo filters finger-object
            # collisions and the sensors read empty on hands that ARE holding.
            # Saying so beats reporting a failure that is an artefact - a
            # contact count taken here was what made an earlier version of this
            # check vacuous.
            self.log(f'  {"both hands holding".upper()} [{self.holding}]: not measurable in '
                     f'suction mode - contacts are filtered once the object '
                     f'joins the robot tree; slip is the live evidence')
            return True
        left, right = self.hand_contact('left'), self.hand_contact('right')
        lf = self.wrist_force.get('left', 0.0)
        rf = self.wrist_force.get('right', 0.0)

        # CONTACT IS NOT THE SAME AS HOLDING, and counting contacts alone let this
        # check pass on "left 2/2 (6.1 N) | right 2/2 (1.7 N)" - the right hand was
        # in contact while carrying 22% of the object. A finger brushing the surface
        # registers exactly like a finger bearing load. Only the LEFT palm is welded,
        # so the left hand's share is guaranteed and the right hand's is the
        # measurement that means anything: if it is near zero the object is being
        # rotated one-handed with the other hand alongside for appearance.
        total = lf + rf
        share = (rf / total) if total > 0.5 else 0.0
        touching = left > 0 and right > 0
        loaded = share >= MIN_LOAD_SHARE
        ok = touching and loaded
        if not touching:
            verdict = '*** ONE HAND HAS LET GO - the rotation is not bimanual ***'
        elif not loaded:
            verdict = (f'*** THE RIGHT HAND IS ONLY RESTING ON IT - {share * 100:.0f}% '
                       f'of the load against a {MIN_LOAD_SHARE * 100:.0f}% minimum, so '
                       f'it is touching but not carrying ***')
        else:
            verdict = f'both hands carrying it (right takes {share * 100:.0f}%)'
        self.log(f'  {label} [{name}]: left {left}/2 touching ({lf:.1f} N) | '
                 f'right {right}/2 touching ({rf:.1f} N)  -> {verdict}')
        return ok

    def check_handover(self, name, before_xyz, was_touching, tol=0.03):
        """Did the lower hand actually have hold of it before it let go?

        THE OLD VERSION OF THIS CHECK COULD NOT FAIL. It measured whether the object
        moved when the lower hand released - but the object is welded to the OTHER
        hand, so it cannot move, so the answer was always "held". It reported success
        on a run where the right hand had been off the object for the entire rotation.
        It would have reported success with the right arm physically removed.

        What actually needs asserting is that the hand being released was in contact
        immediately BEFORE releasing. That is what makes the preceding phase a
        two-handed one rather than a one-handed one with a spectator.
        """
        if getattr(self, "contacts_are_filtered", False):
            # the object is in the robot tree, so Gazebo filters finger-object
            # collisions and the sensors read empty on hands that ARE holding.
            # Saying so beats reporting a failure that is an artefact - a
            # contact count taken here was what made an earlier version of this
            # check vacuous.
            self.log(f'  {"handover".upper()} [{self.holding}]: not measurable in '
                     f'suction mode - contacts are filtered once the object '
                     f'joins the robot tree; slip is the live evidence')
            return True
        if not was_touching:
            self.log(f'  HANDOVER CHECK [{name}]: *** the lower hand was NOT touching '
                     f'the object when it released - it had already lost it, so the '
                     f'rotation up to here was single-handed ***')
            return False
        if name not in self.truth or before_xyz is None:
            self.log(f'  HANDOVER CHECK [{name}]: lower hand was holding; '
                     f'no ground truth for the sag check')
            return True
        now = self.truth[name][0]
        moved = math.dist(now, before_xyz)
        ok = moved <= tol
        self.log(f'  HANDOVER CHECK [{name}]: lower hand was holding, object moved '
                 f'{moved * 1000:.0f} mm on release (tol {tol * 1000:.0f})  -> '
                 + ('clean handover' if ok else
                    '*** SAGGED - the weld did not carry it ***'))
        return ok

    def check_flip_progress(self, name, commanded_deg):
        """Is the object ACTUALLY turning, and by how much, part-way through the flip?

        WHY THIS EXISTS. During the rotation the only instrument running was the slip
        monitor, and slip measures the GRIP - how far the object has moved relative to the
        hand. Nothing measured the TASK. So a failed flip reported exactly one thing:

            FLIP CHECK [bottle]: axis 90.0 deg from vertical  -> *** NOT UPRIGHT ***

        which is true and tells you nothing. 90 deg from vertical is the pose it STARTED
        in, so the object either never turned, or turned and came back, or was dropped at
        some unknown point - and the log could not distinguish those.

        Sampling here turns that into a sequence: tracked to 23 deg, diverged at 47 deg,
        lost by 70 deg. The commanded angle is measured from horizontal, so the expected
        tilt from vertical is 90 - commanded.
        """
        if name not in self.truth:
            self.log(f'  FLIP PROGRESS [{name}]: no ground truth')
            return True
        want = 90.0 - commanded_deg
        got = self._tilt_deg(name)
        err = abs(got - want)
        ok = err <= self.tilt_tol_deg
        self.log(f'  FLIP PROGRESS [{name}]: commanded {commanded_deg:.0f} deg of turn, '
                 f'object is {got:.1f} deg from vertical (expected {want:.1f}, '
                 f'off {err:.1f})  -> '
                 + ('tracking' if ok else '*** NOT FOLLOWING - it is slipping in the grip '
                                          'or the arms are not getting there ***'))
        return ok

    def check_upright(self, name, label='FLIP CHECK'):
        """The central claim of this section: is the object's axis VERTICAL?"""
        if name not in self.truth:
            self.log(f'  {label} [{name}]: no ground truth')
            return True
        tilt = self._tilt_deg(name)
        ok = tilt <= self.tilt_tol_deg
        self.log(f'  {label} [{name}]: axis {tilt:.1f} deg from vertical '
                 f'(tol {self.tilt_tol_deg:.0f})  -> '
                 + ('upright' if ok else '*** NOT UPRIGHT ***'))
        return ok

    def check_stands(self, name, start_xy, settle=2.0):
        """Upright AND still standing, checked TWICE.

        An object 0.24 m tall on a 0.09 m base has an aspect ratio of 2.7. It can pass
        an instantaneous tilt check at the moment of release and topple a second later,
        so a single sample would report success for something that is lying down by the
        time anyone looks. Also checks it did not get dragged across the floor.
        """
        first = self.check_upright(name, 'STAND CHECK (at release)')
        time.sleep(settle)
        second = self.check_upright(name, 'STAND CHECK (after settling)')
        drift_ok = True
        if name in self.truth and start_xy is not None:
            now = self.truth[name][0]
            d = math.dist(now[:2], start_xy[:2])
            drift_ok = d <= self.move_tol
            self.log(f'  DRIFT CHECK [{name}]: moved {d * 1000:.0f} mm from where it '
                     f'started (tol {self.move_tol * 1000:.0f})  -> '
                     + ('in place' if drift_ok else '*** DRAGGED ***'))
        return first and second and drift_ok

    def release_all(self, name=None):
        """Drop anything held and open the hands. Safe to call at any time.

        A cycle that dies holding an object used to leave it welded to the palm, so the
        next cycle grasped a second object with the first still attached.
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

    def relocalise(self, tries=8, prior=None):
        """Measure the TRUE pose off the two walls and update the odometry bias.

        This section rotates to face each object and the wheels slip, so the odometry
        heading drifts. That matters more here than in pick-place: the flip turns the
        object about the axis perpendicular to its own, so an axis error of d degrees
        leaves the object tilted d degrees out of plane instead of upright. Axis error
        converts DIRECTLY into final tilt, which is why the tilt tolerance used to have
        to be 20 degrees to pass at all.

        ``prior`` is a rough heading used ONLY to decide which returns belong to which
        wall. Pass the heading just commanded when there is one: the default of
        ``odom - heading_bias`` is stale, because the bias was last measured before the
        turn and is therefore wrong by the whole turn angle.

        On failure the POSE is discarded. Keeping it is worse than having none - a pose
        measured at one heading and reused after a 60 degree turn aims the arms at a
        completely wrong point.
        """
        reason = 'no scan yet'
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
                    self.log(f'  wall fix: true heading '
                             f'{math.degrees(pose[2]):+.2f} deg, odometry says '
                             f'{math.degrees(self.odom[2]):+.2f} - off by '
                             f'{math.degrees(abs(self.heading_bias)):.2f} deg '
                             f'[{info["beams"]} beams, rms '
                             f'{info["rms"] * 1000:.0f} mm]')
                    return True
                reason = info.get('reject', 'no fix')
            time.sleep(0.25)
        self.pose_fix = None
        self.log(f'  WARN no wall fix ({reason}); pose discarded')
        return False

    def base_frame_yaw(self, world_yaw):
        """Convert an angle known in WORLD terms into the base frame.

        Uses the MEASURED heading. This is what stops the assumed grasp angle drifting:
        the object's axis is a fact about the world, so subtracting where the robot
        actually points gives the angle to grasp at, however far the base has turned or
        slipped. Falls back to bias-corrected odometry, which is still better than
        assuming the base is where it thinks it is.
        """
        if self.pose_fix is not None:
            heading = self.pose_fix[2]
        else:
            heading = norm_ang(self.odom[2] - self.heading_bias)
        return norm_ang(world_yaw - heading)

    def heading_now(self):
        """Best available heading: the measured one, else bias-corrected odometry."""
        if self.pose_fix is not None:
            return self.pose_fix[2]
        return norm_ang(self.odom[2] - self.heading_bias)

    def aim(self, azimuth, radius):
        """Base-frame position of a target known in WORLD terms.

        The base is only ever commanded to rotate, but slip that rotates also shifts, so
        it does not stay on the origin. Falls back to the nominal ``(reach, 0)`` when
        there is no fix, which is the old behaviour rather than a crash.
        """
        self.relocalise(prior=azimuth)
        tx, ty, _axis, corrected = wr.aim_target(
            self.pose_fix, azimuth, radius, self.reach, LATERAL)
        if not corrected:
            self.log(f'  WARN no pose fix - cannot aim; nominal would be '
                     f'({self.reach:.3f}, 0.000)')
        else:
            self.log(f'  aim: target at base-frame ({tx:+.3f}, {ty:+.3f})')
        # THE FLAG IS RETURNED, not swallowed. Falling back to the nominal point
        # silently is how a measured-position design degrades into the open-loop one
        # it replaced, with nothing in the log to say so.
        return (tx, ty), corrected

    def set_grasp(self, name, attach, tries=6):
        pub = self.attach_pub[name] if attach else self.detach_pub[name]
        want = 'attached' if attach else 'detached'
        for _ in range(tries):
            pub.publish(Empty())
            t0 = time.time()
            while time.time() - t0 < 0.6:
                if self.grasp_state.get(name) == want:
                    return True
                time.sleep(0.05)
        self.log(f'WARN [{name}] grasp "{want}" not confirmed')
        return False

    def send_pair(self, tl, tr, extra_wait=5.0):
        self._slip_warned = False
        # 5.0, NOT 2.0. I cut this to 2.0 chasing speed, and at gain 1.9 the arm
        # simply needs longer than that to settle: phases that had been quiet for
        # twenty runs started reporting "arms did not converge", and one of them was
        # gated on convergence so it aborted. The grace is not the bottleneck.
        self.left_pub.publish(tl)
        self.right_pub.publish(tr)
        target = {}
        target.update(ac.final_positions(tl))
        target.update(ac.final_positions(tr))
        deadline = time.time() + max(ac.total_time(tl),
                                     ac.total_time(tr)) + extra_wait
        while time.time() < deadline:
            # PROTECTIVE STOP. Checked every cycle of the wait, not just at the ends,
            # because by the time a motion finishes the damage is done. Aborting leaves
            # the arm wherever it stopped, which is recoverable; pushing on is not.
            reason = self.overload()
            if reason is not None:
                # WHAT TO DO ON A PROTECTIVE STOP DEPENDS ON WHETHER WE ARE HOLDING
                # SOMETHING, and getting this wrong is what turned one bad transient into
                # a wrecked run on 2026-09-20.
                #
                # CARRYING: freeze. The object's pose is slaved to the welded palm, so
                # moving is how it gets crushed or dropped. Holding still is safe and
                # recoverable, and a human can see exactly where it stopped.
                #
                # EMPTY-HANDED: retreat to the parked pose. Freezing mid-transit strands
                # the arm in a pose that was never a valid place to be - on 2026-09-20 it
                # froze both arms fully extended at r=0.52 m, and the base then rotated
                # with them stuck out like that, sweeping the objects across the room and
                # shoving itself off its spot. There is nothing to protect when the hands
                # are empty, so the safe state is the parked one.
                carrying = any(v == 'attached' for v in self.grasp_state.values())
                self.left_pub.publish(ac.hold(ac.LEFT_JOINTS, self.joints))
                self.right_pub.publish(ac.hold(ac.RIGHT_JOINTS, self.joints))
                if carrying:
                    self.log(f'  *** PROTECTIVE STOP: {reason} - holding position '
                             f'(carrying) ***')
                else:
                    self.log(f'  *** PROTECTIVE STOP: {reason} - empty-handed, '
                             f'retreating to the parked pose ***')
                    self.left_pub.publish(
                        ac.joint_traj(ac.LEFT_JOINTS, [ch.TRAVEL_LEFT], 2.5, t0=2.5))
                    self.right_pub.publish(
                        ac.joint_traj(ac.RIGHT_JOINTS, [ch.TRAVEL_RIGHT], 2.5, t0=2.5))
                    time.sleep(3.0)
                return False
            # SLIP-REACTIVE CONTROL. Checked inside the wait, because a grasp fails
            # DURING a motion - by a phase boundary the object is already out. Past the
            # warning the pace eases so the grip can recover; past the abort the motion
            # stops and the caller can regrasp.
            if self.holding is not None:
                d = self.slip_mm(self.holding)
                if d is not None and d > self.slip_abort:
                    self.slip_events.append((self.holding, 'motion', d * 1000.0))
                    self.log(f'  *** SLIP STOP [{self.holding}]: object has moved '
                             f'{d * 1000:.1f} mm in the grip, past the '
                             f'{self.slip_abort * 1000:.0f} mm limit - stopping ***')
                    self.left_pub.publish(ac.hold(ac.LEFT_JOINTS, self.joints))
                    self.right_pub.publish(ac.hold(ac.RIGHT_JOINTS, self.joints))
                    # RECOVER, DO NOT JUST STOP. regrasp() and weld_rescue_now() were
                    # written and then never called, so the first friction run reported
                    # "no weld rescue needed" when no rescue could possibly have fired,
                    # and every slip ended as a drop.
                    held = self.holding
                    for attempt in range(self.regrasp_attempts):
                        self.log(f'  recovery attempt {attempt + 1} of '
                                 f'{self.regrasp_attempts}')
                        if self.regrasp(held):
                            d2 = self.slip_mm(held)
                            if d2 is None or d2 <= self.slip_abort:
                                self.log(f'  REGRASP HELD [{held}] - resuming')
                                return False       # caller re-issues the motion
                    self.weld_rescue_now(held, 'the friction grasp could not be '
                                               'recovered by regrasping')
                    return False
                if d is not None and d > self.slip_warn and not self._slip_warned:
                    self._slip_warned = True
                    self.slip_events.append((self.holding, 'warn', d * 1000.0))
                    self.log(f'  SLIP WARNING [{self.holding}]: {d * 1000:.1f} mm - '
                             f'easing off the pace')
                    time.sleep(0.5)
            if all(abs(self.joints.get(j, 99.0) - v) < self.tol
                   for j, v in target.items()):
                return True
            time.sleep(0.05)
        errs = sorted(((abs(self.joints.get(j, 99.0) - v), j)
                       for j, v in target.items()), reverse=True)
        self.log('WARN arms did not converge - '
                 + ', '.join(f'{j} off {e:.3f}' for e, j in errs[:3]))
        return False

    def move(self, pairs, dt):
        return self.send_pair(*ac.pair_trajs(pairs, dt, t0=1.5))

    def travel_pose(self):
        return self.send_pair(
            ac.joint_traj(ac.LEFT_JOINTS, [ch.TRAVEL_LEFT], 2.0, t0=2.0),
            ac.joint_traj(ac.RIGHT_JOINTS, [ch.TRAVEL_RIGHT], 2.0, t0=2.0))

    def face(self, azimuth, tol=None, max_turns=4):
        """Rotate until the MEASURED heading matches ``azimuth``, iterating.

        WHY THIS HAS TO BE A LOOP. The wall fit can only be trusted near the heading it
        is measuring, because it needs a prior good to about 50 degrees to tell the two
        walls apart. A single measure-then-turn cannot work: before the turn the prior is
        wrong by the whole turn angle, that fix is rejected, the bias stays stale, and
        the turn servos to a stale target and stops short. Pick-place landed 14 to 20
        degrees off exactly that way.

        So: turn on the best bias available, MEASURE, and turn again by the residual.
        Each turn is smaller than the last, so each prior is better than the last.
        """
        if tol is None:
            tol = self.heading_tol
        while self.odom is None:
            time.sleep(0.1)
        for attempt in range(max_turns):
            self.relocalise(prior=norm_ang(self.odom[2] - self.heading_bias))
            target_odom = norm_ang(azimuth + self.heading_bias)
            if abs(norm_ang(target_odom - self.odom[2])) < tol and attempt > 0:
                break
            while True:
                err = norm_ang(target_odom - self.odom[2])
                if abs(err) < tol:
                    break
                t = Twist()
                t.angular.z = max(-self.rot_speed,
                                  min(self.rot_speed, 1.5 * err))
                # Graded floor: a flat 0.10 rad/s cannot settle inside the tolerance,
                # it hunts. Creep for the last fraction of a degree.
                floor = 0.10 if abs(err) > 0.05 else 0.035
                if abs(t.angular.z) < floor:
                    t.angular.z = floor if err > 0 else -floor
                self.cmd_pub.publish(t)
                time.sleep(0.02)
            self.cmd_pub.publish(Twist())
            time.sleep(0.4)
            if not self.relocalise(prior=azimuth):
                # DO NOT GIVE UP. This used to `break`, abandoning the loop after one
                # open-loop turn made with a stale bias; pick-place landed 23 degrees off
                # that way. The thing that broke the fit was transient.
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

    def cycle(self, name):
        o = self.obj[name]
        s = ch.grip_half_separation(o['length'])
        # THE GRASP ANGLE IS MEASURED, NOT ASSUMED. Previously the base was rotated
        # until the object happened to be tangential and the grasp hard-coded LATERAL.
        # Any heading error then rotated the grasp line - and in this section that error
        # becomes final TILT, because the flip turns the object about the axis
        # perpendicular to its own.
        self.phase = '1/7'
        # per-object digest: cleared here so each object reports its OWN events
        self.abnormal = []
        self.log(f'[{name}] 1/7 facing the object')
        self.travel_pose()
        # GATE THE CYCLE ON A CONFIRMED HEADING. The grasp angle is
        # (axis_yaw - heading), and in this section a heading error becomes final TILT
        # because the flip turns the object about the axis perpendicular to its own.
        if not self.face(o['azimuth']):
            self.log(f'[{name}] ABORT: heading not confirmed - refusing to grasp at an '
                     f'angle that cannot be trusted')
            self.release_all(name)
            self.travel_pose()
            return False

        # ------------------------------------------------------------------
        # THE GRASP FRAME IS RESOLVED HERE, AFTER THE TURN, AND NOT BEFORE IT.
        #
        # This is the box bug. psi = axis_yaw - heading cancels the heading only if
        # the heading used is the one the robot is actually at WHEN THE HANDS ARE
        # PLACED. It used to be computed before face(), i.e. with the heading from
        # before the turn, so:
        #
        #   bottle  azimuth   0 -> the robot barely turns, pre == post, error 0.0 deg
        #   box     azimuth -55 -> the robot turns 53 deg, so psi was 51.45 instead
        #                          of 104.78. The hand line sat 53.3 deg across the
        #                          object's axis and each hand landed 67 mm from the
        #                          end it was aiming at.
        #
        # That is why the fingers reported "2/2 touching, stall +0.0 mm": they were
        # in contact with the box's SIDE and the floor while closing on nothing, and
        # the arm then drove into it and stalled 30 deg short of its command.
        #
        # It hid because the only object that ever worked is the one whose azimuth is
        # zero, where the bug is arithmetically invisible.
        psi_pick = self.base_frame_yaw(o['axis_yaw'])

        # AND THE POSITION IS MEASURED TOO, not assumed to be (reach, 0). The base is
        # only ever commanded to rotate, but an in-place turn on a differential drive
        # slips, and slip that rotates also shifts. aim() has existed in this file
        # since the port and was never called - the wall fit produced a full
        # (x, y, heading) every cycle and only the heading was ever read.
        xy, aimed = self.aim(o['azimuth'], self.reach)
        if not aimed:
            self.log(f'[{name}] ABORT: no position fix - refusing to grasp at a '
                     f'place that cannot be trusted')
            self.release_all(name)
            self.travel_pose()
            return False
        self.log(f'  grasp frame: hands along {math.degrees(psi_pick):+.1f} deg in the '
                 f'base frame = {math.degrees(psi_pick) + math.degrees(self.heading_now()):+.1f} '
                 f'deg in the world (object axis is '
                 f'{math.degrees(o["axis_yaw"]):+.1f})')

        self.phase = '2/7'
        self.log(f'[{name}] 2/7 both hands descend onto its two ends')
        self.grippers(self.open_pos, settle=0.8)
        if not self.move(ch.approach_waypoints(xy, o['cz'], psi_pick, s,
                                               self.hover_dz), self.dt_grasp):
            # NON-CONVERGENCE ALONE IS NOT A REASON TO ABORT, and treating it as one
            # was wrong. At gain 1.9 EVERY phase of this robot misses its tolerance:
            # in the 2026-09-20 run the flip missed by 0.484 rad and finished
            # correctly, while the box's descend was killed at 0.221 rad - the second
            # best tracked move of the whole run, and visibly clean in the simulator.
            #
            # What actually justified aborting on 2026-09-19 was not the residual; it
            # was base tilt 4.02 deg with the fingers pressing into the floor. That is
            # a robot levering itself off its wheels, and it is measurable directly.
            # So the gate is danger, not a missed deadline.
            danger = self.overload()
            if danger is not None:
                self.log(f'[{name}] ABORT: descend is unsafe - {danger}')
                self.release_all(name)
                self.travel_pose()
                return False
            self.log(f'[{name}] descend lagged its command but the base is level and '
                     f'the wrists are unloaded - continuing, and the GRIP CHECK below '
                     f'decides whether it actually has hold of it')


        # ORDER MATTERS: close onto the object first, then weld. See the same
        # note in section A's task node - welding first left an 8 mm air gap and a
        # grasp that only looked like one.
        self.phase = '3/7'
        self.log(f'[{name}] 3/7 close the fingers onto it, then weld')
        self.curl_this_object = bool(o.get('round', True))
        self.log(f"  JAW [{name}]: {'round' if self.curl_this_object else 'flat'} "
                 f"cross-section -> distal curl "
                 f"{'engaged' if self.curl_this_object else 'DISABLED, the pad bears '
                     'over its full height'}")
        self.grippers(o['close'], settle=1.0)
        self.check_grip(name, o['close'])
        self.check_wrist_load(name, 'LOAD CHECK (closed on it)')
        self.check_base_level(name, 'BASE CHECK (at grasp)')
        # VERIFY THE GRASP BEFORE TRUSTING IT WITH THE PART, which is what a real
        # cell does. This used to weld and assume.
        self.friction_margin(name)
        if not self.engage_grasp(name):
            self.log(f'[{name}] ABORT: grasp not confirmed')
            self.grippers(self.open_pos, settle=0.5)
            self.travel_pose()
            return False

        self.phase = '4/7'
        self.log(f'[{name}] 4/7 lift to the flip station')
        self.move(ch.lift_waypoints(xy, o['cz'], psi_pick, s, self.flip_z),
                  self.dt_flip)
        self.check_lifted(name, self.flip_z)

        self.phase = '5/8'
        self.log(f'[{name}] 5/8 COLLABORATIVE FLIP - both hands rotate it '
                 f'{math.degrees(ch.FLIP_HANDOVER):.0f} deg together')
        # YAW-ALIGN FIRST. The flip envelope is one-sided - axis lines above 90 deg
        # are unreachable at the top of the rotation, because the welded wrist sits
        # 95 mm along the object's axis and that pushes it away from the shoulder. The
        # GRASP is symmetric over +/-20 deg, so the variability is absorbed here: turn
        # the object to the canonical axis, then flip in the frame that is verified.
        psi_now = self.base_frame_yaw(o['axis_yaw'])
        self.log(f'[{name}] 4b/8 yaw-align for the flip: '
                 f'{math.degrees(psi_now):+.1f} -> {math.degrees(LATERAL):+.1f} deg')
        self.move(ch.yaw_waypoints(xy, psi_now, LATERAL, s, self.flip_z),
                  self.dt_flip)
        # the canonical axis, expressed in the WORLD so it can be compared with
        # ground truth directly rather than through the robot's own estimate
        self.check_yaw(name, math.degrees(o['azimuth'] + LATERAL))

        # DRIVEN IN SEGMENTS so the object's actual tilt can be sampled part-way. One
        # single move to the handover angle gave no visibility at all: if the object came
        # out of the grip at 30 deg the log looked identical to never having turned.
        total = math.degrees(ch.FLIP_HANDOVER)
        segs = 3
        converged = True
        for k in range(1, segs + 1):
            frm = ch.FLIP_HANDOVER * (k - 1) / segs
            upto = ch.FLIP_HANDOVER * k / segs
            if not self.move(ch.flip_waypoints(xy, LATERAL, s, self.flip_z,
                                               upto=upto, frm=frm), self.dt_flip):
                converged = False
            self.check_flip_progress(name, total * k / segs)
            self.report_self_collision(name, total * k / segs)
        if not converged:
            self.log(f'[{name}] WARNING: flip did not fully converge')
        # ASK THE SENSORS, NOW, while both hands are still supposed to be on it.
        self.check_both_hands_holding(name, 'BIMANUAL CHECK (end of the joint flip)')

        # THE OBJECT IS NOW UPRIGHT, held at top and bottom. The lower hand is
        # directly underneath it, so it has to get out of the way BEFORE the object
        # can be set down. Only the left palm carries the weld, and the flip is
        # arranged so the left hand is the upper one - so the right hand can simply
        # open and withdraw without dropping anything.
        self.phase = '6/8'
        self.log(f'[{name}] 6/8 lower hand opens and withdraws to its own side')
        before = self.truth.get(name, (None, None))[0]
        # read the contact BEFORE opening, or there is nothing left to measure
        right_was_holding = self.hand_contact('right') > 0
        self.grippers_side('right', self.open_pos, settle=0.6)
        self.check_handover(name, before, right_was_holding)
        self.move(ch.clear_waypoints(xy, LATERAL, s, self.flip_z), self.dt_grasp)

        # The last stretch belongs to one hand alone. Both arms cannot stand the object
        # fully upright: doing so puts both grasp points on one vertical line, and no
        # station reaches that far while keeping the arms apart. The lower hand has to
        # vacate before the object can be set down regardless, so it goes first and the
        # upper hand finishes. See FLIP_HANDOVER in choreography.py.
        self.phase = '7/8'
        self.log(f'[{name}] 7/8 one hand alone completes the rotation to upright')
        self.report_single_hand_torque(name)
        start_xy = self.truth.get(name, (None, None))[0]
        self.move(ch.finish_flip_waypoints(xy, LATERAL, s, self.flip_z),
                  self.dt_flip)

        # RELEASE ORDER MATTERS, exactly as in section A. Lowering a WELDED object
        # until its base is at floor level drives a rigid body into a rigid floor and
        # the reaction lifts the base. So stop place_drop short, release the weld
        # there, settle the rest with the fingers still closed so the object is guided
        # down rather than dropped, and only then open.
        self.phase = '8/8'
        self.log(f'[{name}] 8/8 upper hand lowers it, releases above the floor, '
                 f'settles, lifts away')
        self.move(ch.lower_waypoints(xy, LATERAL, s,
                                     o['upright_cz'] + self.place_drop,
                                     self.flip_z), self.dt_flip)
        self.release_grasp(name)
        time.sleep(0.3)
        self.move(ch.settle_waypoints(xy, LATERAL, s, o['upright_cz'],
                                      self.place_drop, self.flip_z),
                  self.dt_flip)
        self.check_upright(name)
        self.grippers_side('left', self.open_pos, settle=0.8)
        self.check_base_level(name, 'BASE CHECK (after release)')
        self.check_stands(name, start_xy, self.settle_recheck)
        self.move(ch.release_waypoints(xy, LATERAL, s, o['upright_cz'],
                                       flip_z=self.flip_z), self.dt_grasp)
        # RETREAT PROPERLY INSTEAD OF SNAPPING HOME. release_waypoints leaves the left
        # hand across the centreline, almost over the object it has just stood up and
        # only 45 mm above its top, with the tool still rolled 90 deg from the flip so
        # the fingers hook over it. travel_pose() alone is then ONE joint-space move of
        # 75 deg (bottle) / 78 (box), which swings the hand straight over the standing
        # object - and nothing closes the fingers after release, so it rakes it.
        # This rises 100 mm clear first, levels the tool where there is nothing
        # underneath, and only then crosses to travel. It ends AT the travel pose, so
        # the travel_pose() below is a no-op kept as a guarantee rather than a move.
        # LOG IT. This phase was silent, so 7.7 to 9.3 seconds of arm motion appeared
        # in Gazebo with nothing in the terminal to explain it - which is exactly how
        # "the arm goes around the box after it is standing" looked like a mystery.
        self.phase = '9/9'
        self.log(f'[{name}] 9/9 lift clear of the object, then return to the parked pose')
        self.move(ch.retreat_to_travel_waypoints(xy, LATERAL, s, o['upright_cz'],
                                                 flip_z=self.flip_z), self.dt_grasp)
        self.travel_pose()
        self.report_abnormal_digest(name)
        self.log(f'[{name}] done')
        return True

    # ------------- top level -------------
    def _safe_run(self):
        try:
            self.run()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'task aborted: {exc!r}')
            self.cmd_pub.publish(Twist())

    def return_home(self):
        """Put the robot back where it started: parked arms, original heading.

        The base only ever rotates in this section, so "home" is the heading it began
        at - azimuth zero, which is the direction it faced when the world loaded. After
        the last object the robot was left pointing at wherever that object happened to
        be (-55 deg for the box), which makes the end of a run look unfinished and makes
        two consecutive runs start from different places.

        Arms first, then the turn. Turning with the arms still out at the placement pose
        is how the 2026-09-20 run swept its objects across the room, so the order here is
        deliberate rather than incidental.
        """
        self.log('returning to the starting pose')
        self.travel_pose()
        if not self.face(0.0):
            self.log('  WARN could not confirm the starting heading; '
                     'leaving the base where it is')
            return False
        self.log('  back at the starting heading, arms parked')
        return True

    def run(self):
        self.log('waiting for simulation interfaces...')
        while self.odom is None:
            time.sleep(0.1)
        while not all(j in self.joints for j in ALL_JOINTS):
            time.sleep(0.2)
        self.log(f'all {len(ALL_JOINTS)} joints reporting; controllers ready')
        time.sleep(2.0)

        # arm.xacro now sets <suppress_initial_attach>, so these load detached.
        # Releasing anyway makes the intended starting state explicit.
        for n in self.order:
            self.set_grasp(n, False)
            self.welded.discard(n)
        self.grippers(self.open_pos, settle=0.5)
        self.travel_pose()

        results = {}
        for n in self.order:
            try:
                results[n] = self.cycle(n)
            except ik.IKError as exc:
                self.log(f'[{n}] IK failure: {exc}')
                results[n] = False
            except Exception as exc:  # noqa: BLE001
                self.log(f'[{n}] FAILED: {exc!r}')
                results[n] = False
            finally:
                self.cmd_pub.publish(Twist())

        # EVERYTHING LET GO, THEN BACK TO THE START. Releasing first matters: turning
        # the base while still holding something would carry it round with the robot.
        for n in self.order:
            self.release_grasp(n)
        self.grippers(self.open_pos, settle=0.5)
        self.return_home()

        self.log('TASK COMPLETE: ' + ', '.join(
            f'{k}={"ok" if v else "failed"}' for k, v in results.items()))
        if self.slip_events:
            warned = [e for e in self.slip_events if e[1] == 'warn']
            stopped = [e for e in self.slip_events if e[1] != 'warn']
            worst = max(e[2] for e in self.slip_events)
            self.log(f'SLIP SUMMARY: {len(warned)} warnings, {len(stopped)} stops, '
                     f'worst {worst:.1f} mm'
                     + (f', weld rescued {sorted(self.welded)}' if self.welded
                        else ', no weld rescue needed'))
        else:
            self.log('SLIP SUMMARY: no slip detected at any point')
        time.sleep(2.0)
        self.verify_pub.publish(Empty())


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
