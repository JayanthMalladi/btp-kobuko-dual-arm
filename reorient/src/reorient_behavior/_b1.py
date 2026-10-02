import pathlib

P = pathlib.Path('reorient_behavior/task_node.py')
s = P.read_text()


def sub(old, new, label, count=1):
    global s
    assert old in s, f'NO MATCH: {label}'
    assert s.count(old) == count, f'{label}: {s.count(old)} matches'
    s = s.replace(old, new)
    print(f'  ok  {label}')


sub("from sensor_msgs.msg import JointState",
    "from sensor_msgs.msg import JointState, LaserScan",
    'import LaserScan')
sub("from . import choreography as ch",
    "from . import choreography as ch\nfrom . import wall_ref as wr",
    'import wall_ref')

sub("        self.place_drop = float(p('place_drop', 0.010))",
    """        self.place_drop = float(p('place_drop', 0.010))
        self.wall_band = tuple(float(v) for v in p('wall_band', [0.15, 1.60]))
        self.wall_max_rms = float(p('wall_max_rms', 0.03))
        self.heading_tol = float(p('heading_tol', 0.004))
        # Corrected pose (x, y, heading) from the two walls, or None. Never stale:
        # relocalise() clears it on failure rather than reusing an old measurement.
        self.pose_fix = None
        # Odometry heading minus TRUE heading, measured off the walls. Zero until the
        # first fix. This section rotates to face three azimuths and the wheels slip,
        # so without it the assumed grasp angle drifts - and here an axis error becomes
        # final TILT, because the flip rotates about the axis perpendicular to the
        # object's own.
        self.heading_bias = 0.0
        self.scan = None""",
    'localisation parameters')

sub("        self.create_subscription(JointState, '/joint_states', self._on_js, 20)",
    """        self.create_subscription(JointState, '/joint_states', self._on_js, 20)
        self.create_subscription(LaserScan, '/scan',
                                 lambda m: setattr(self, 'scan', m), 5)""",
    'scan subscription')

# ---------------- localisation methods, ported from section A ----------------
sub("    def set_grasp(self, name, attach, tries=6):",
    '''    def relocalise(self, tries=8, prior=None):
        """Measure the TRUE pose off the two walls and update the odometry bias.

        ``prior`` is a rough heading used ONLY to decide which returns belong to which
        wall. Pass the heading just commanded when there is one: the default of
        ``odom - heading_bias`` is stale, because the bias was last measured before the
        turn and is therefore wrong by the whole turn angle. In section A that produced
        a 61 degree prior error, the fit locked onto the wrong wall, and the reported
        heading was 19 degrees out.

        Returns True if a fix was obtained. On failure the POSE is discarded - keeping
        it is worse than having none, because a pose measured at one heading and reused
        after a 60 degree turn aims the arms at a completely wrong point.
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
                    self.log(f'  wall fix: true heading '
                             f'{math.degrees(pose[2]):+.2f} deg, odometry says '
                             f'{math.degrees(self.odom[2]):+.2f} - off by '
                             f'{math.degrees(abs(self.heading_bias)):.2f} deg '
                             f'[{info["beams"]} beams, rms '
                             f'{info["rms"] * 1000:.0f} mm]')
                    return True
                reason = info.get('reject', 'no fix')
            else:
                reason = 'no scan yet'
            time.sleep(0.25)
        self.pose_fix = None
        self.log(f'  WARN no wall fix ({reason}); pose discarded')
        return False

    def base_frame_yaw(self, world_yaw):
        """Convert an angle known in WORLD terms into the base frame.

        Uses the MEASURED heading. This is what stops the assumed grasp angle drifting
        with the odometry: the object's axis is a fact about the world, so subtracting
        where the robot actually points gives the angle to grasp at, however far the
        base has turned or slipped.
        """
        if self.pose_fix is not None:
            heading = self.pose_fix[2]
        else:
            heading = norm_ang(self.odom[2] - self.heading_bias)
        return norm_ang(world_yaw - heading)

    def aim(self, azimuth, radius):
        """Base-frame position of a target known in WORLD terms.

        The base is only ever commanded to rotate, but slip that rotates also shifts,
        so it does not stay on the origin. This converts the target's known world
        position into the frame the robot is actually in. Falls back to the nominal
        ``(reach, 0)`` when there is no fix, which is the old behaviour.
        """
        self.relocalise(prior=azimuth)
        tx, ty, _axis, corrected = wr.aim_target(
            self.pose_fix, azimuth, radius, self.reach, LATERAL)
        if not corrected:
            self.log(f'  WARN no pose fix - aiming nominally at '
                     f'({self.reach:.3f}, 0.000)')
        else:
            self.log(f'  aim: target at base-frame ({tx:+.3f}, {ty:+.3f})')
        return tx, ty

    def set_grasp(self, name, attach, tries=6):''',
    'relocalise / base_frame_yaw / aim')

# ---------------- iterative face, replacing the open-loop one ----------------
old_face = s[s.index("    def face(self, azimuth, tol=0.005):"):
             s.index("    def travel_pose(self)")] \
    if "    def travel_pose(self)" in s[s.index("    def face(self, azimuth, tol=0.005):"):] \
    else None
i0 = s.index("    def face(self, azimuth, tol=0.005):")
i1 = s.index("\n    def ", i0 + 10)
old_face = s[i0:i1]
new_face = '''    def face(self, azimuth, tol=None, max_turns=4):
        """Rotate until the MEASURED heading matches ``azimuth``, iterating.

        WHY THIS HAS TO BE A LOOP. The wall fit can only be trusted near the heading it
        is measuring, because it needs a prior good to about 50 degrees to tell the two
        walls apart. A single measure-then-turn therefore cannot work: before the turn
        the prior is wrong by the whole turn angle, that fix is rejected, the bias stays
        stale, and the turn servos to a stale target and stops short. Section A landed
        14 to 20 degrees off that way.

        So: turn on the best bias available, MEASURE, and turn again by the residual.
        Each turn is smaller than the last, so each prior is better.
        """
        if tol is None:
            tol = self.heading_tol
        while self.odom is None:
            time.sleep(0.1)

        for attempt in range(max_turns):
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
                break
            true_h = norm_ang(self.odom[2] - self.heading_bias)
            residual = norm_ang(azimuth - true_h)
            self.log(f'  facing {math.degrees(azimuth):+.0f} deg: pass '
                     f'{attempt + 1}, measured {math.degrees(true_h):+.2f}, '
                     f'residual {math.degrees(residual):+.2f} deg')
            if abs(residual) < math.radians(0.6):
                return True
        return False
'''
s = s[:i0] + new_face + s[i1:]
print('  ok  face() replaced with the iterative version')

P.write_text(s)
print('B localisation port complete')
