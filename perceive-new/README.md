# Section C — Sense, Decide, Act (the integrated fixed-base system)

ROS 2 Jazzy + Gazebo Harmonic.

| Section | Scope | Folder |
|---|---|---|
| A | fixed base, **told** where things are, place on shelf | `pick-place` |
| B | fixed base, **told** where things are, collaborative flip | `reorient` |
| **C** | fixed base, **senses** pose, **decides** place vs flip | this one |
| D | C + navigation and docking | the finished project |

## What section C does

Nothing tells the robot where the objects are any more. Per object:

```
turn to look → SENSE pose from the workspace camera → decide:
      already upright → pick,             turn to shelf, place
      lying           → pick, FLIP 90°,   turn to shelf, place
```

The base still never translates — it only rotates in place. That keeps
navigation out of this section entirely, so a failure here can only be
perception or manipulation.

## What is genuinely new

**The grasp-target contract is now filled by sensing.** Sections A and B were
handed a centre position, an axis angle and a size from a YAML file. Perception
now publishes those same fields on `/targets` and the config no longer contains
any object position. The manipulation code did not change — which is the payoff
for freezing that contract back in section A.

**The robot decides.** Objects start in mixed states: the bottle already
upright, the can and box lying at 18° and 22° off tangential. Nothing in the
config says so. From above, an upright bottle is a small circle and a lying one a
long rectangle, so `minAreaRect` gives the extent and the classification is a
size comparison against the model.

**Arbitrary object angles — the 6-DOF payoff.** Earlier sections needed objects
at a known angle, and the 4-DOF arm *could not* do otherwise: the finger closing
direction was not independently controllable. The wrist roll now aligns the
fingers to whatever angle is measured.

## The accuracy budget was derived before the detector was written

| Quantity | Value | Where it comes from |
|---|---|---|
| Grasp tolerance | 16 mm | can's finger clearance: 62 mm opening − 6 mm pad − 40 mm half-width |
| Angle allowance | 6° | costs 7 mm of the budget at the longest grip offset |
| **Perception requirement** | **≈9 mm, 6°** | what is left |
| Camera resolution | ~1.4 mm/px | 640 px over ~0.9 m at the workspace |
| Margin | ~6 px | requirement ÷ resolution |

Building a detector first and discovering afterwards that it is not accurate
enough is the trap this project fell into before. `test_perceive.py` asserts the
budget stays positive and clears 5 px, so shrinking a finger or fattening an
object fails the test rather than the demo.

## The one hard constraint, and why it defines section D

Both hands grip the object's two ends, so the object's axis must have a lateral
component relative to the direction from the robot to it. If the axis points
**radially** — straight at the robot — the two grip points sit at different
distances on the centreline and the arms must cross.

**Rotating the base does not fix this.** Rotation about the base centre changes
the azimuth to the object but leaves the angle between its axis and the radial
direction unchanged — that angle is invariant. So a radially aligned object
cannot be gripped two-handed from a fixed base at all. It needs the base to move
*sideways*.

The task detects this (`graspable_axis`, ±35° window), reports it, and moves on
rather than flailing. That is not a workaround — it is section D's requirement
stated precisely: **position the base so the object's axis is roughly
tangential.** A much better-posed navigation goal than "drive to the object".

## Build and run

```bash
cd ~/Desktop/project/perceive
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch perceive_gazebo perceive.launch.py
ros2 launch perceive_gazebo perceive.launch.py autostart:=false   # sim only

ros2 topic echo /targets     # watch what perception measures, live
```

## Success is a number

`verify_node` applies **both** earlier tests at once — on the shelf (A) and
upright (B):

```
==========================================================================
SECTION C VERIFICATION - on the shelf AND upright?
==========================================================================
  bottle   PASS  pos (-0.279,+0.101,0.204)  placed=y upright=y tilt  2.1 deg
  can     PASS  pos (-0.301,+0.002,0.213)  placed=y upright=y tilt  4.7 deg
  box      FAIL  pos (-0.284,-0.098,0.041)  placed=n upright=n tilt 88 deg  [off shelf by 0.174 m]
--------------------------------------------------------------------------
  RESULT: 2/3 objects on the shelf and standing
==========================================================================
```

## Offline validation — run before every launch

```bash
cd src/perceive_behavior && python3 test/test_perceive.py
```

Seven checks. The important one is **`test_randomized_poses_all_solve`**: it
samples random positions across the reach annulus and random angles across the
graspable window, and requires every waypoint of the resulting cycle — both the
flip and no-flip paths — to be reachable. That is the offline equivalent of the
randomized trials, and it is what caught two real design errors while this
section was being built:

1. an early version carried the object from the front of the robot to the back
   *in the base frame*, routing it straight through the arms' dead zone. Fixed by
   turning the base instead, so the held object stays in front;
2. the flip only solves at its canonical geometry, so picking an object
   off-centre or at an angle and flipping it *in place* failed part-way through
   the rotation. Fixed by a **normalisation** phase: once held, the object is
   moved to the canonical flip station before rotating, so the flip is always the
   motion the 36-configuration sweep proved.

## Perception pipeline

Workspace camera at (0.05, 0, 0.62) in `base_link`, pitched 71° down — on a short
forward boom, clearing the base deck by 10 cm. Per frame:

1. HSV threshold per object colour, then a morphological close (shading can split
   a blob, and the largest fragment would misreport both centre and axis)
2. largest contour → `minAreaRect` → centre pixel, extents, angle
3. classify lying vs upright from the pixel aspect, which selects the plane to
   project onto
4. **ray–plane intersection** at the object's mid-height, not the floor — an
   object has height, and projecting its top surface onto z=0 would push the
   estimate outward by ~2 cm, most of the 9 mm budget
5. axis angle from projecting two points along the rectangle's long side, so
   perspective is handled properly
6. confirm lying vs upright from the *measured* extent against the model

The old forward-looking estimator back-projected the **bottom pixel row** onto
the floor, which saturated once a blob clipped the frame — reporting a fixed
distance no matter how close the object got. Looking down, there is no such
degeneracy.

## The robot

Identical across all three sections — `arm.xacro` is byte-identical in
`pick-place`, `reorient` and `perceive`, so the folders describe one machine and
section D does not have to redo the kinematics.

6 DOF per arm: J1 yaw, J2 pitch, J3 elbow, then a spherical wrist (J4 roll,
J5 pitch **±140°**, J6 roll). Shoulders at x 0.08, y ±0.12, z 0.24. Links
0.16+0.16, reach 0.32, gripper 0.07. Two cameras: the mast camera at 0.42 m for
looking across the room (section D needs it) and the workspace camera for
grasping.

## Known gaps

- Objects whose axis is within ±35° of tangential only — by design, see above.
- The two-end grip means hand separation must match object length; hardware would
  need compliant pads and effort-based grip detection.
- Colour-based detection: fine here because the palette is controlled, but a real
  deployment would want shape or learned detection.

---

## What changed after the first simulation run

Section C failed in a way none of its offline checks could see. It inherited all of
sections A and B's faults (see `../pick-place/README.md` — the weld attaching at t=0
had already dragged the objects out of place before perception ever looked at them),
and added two of its own.

**Perception was reporting nonsense.** All three objects came back UPRIGHT when two
were lying, and lying objects measured at roughly half their true length:

```
bottle  extent 0.082 m vs model 0.200/0.060   -> UPRIGHT (it was)
can     extent 0.052 m vs model 0.100/0.080   -> UPRIGHT (it was LYING)
box     extent 0.075 m vs model 0.180/0.060   -> UPRIGHT (it was LYING)
```

The resting state was guessed from pixel aspect ratio against a 1.35 threshold — and a
0.10 x 0.08 object seen from above has an aspect of **1.25**. So every squat object was
declared upright, and that wrong guess then selected the wrong projection plane, which
corrupted the measured length. The two errors reinforced each other. Downstream, the
can's bad position put it out of reach and the box's bad axis got it skipped.

The geometry now lives in **`vision.py`**, which is ROS-free, and the test suite
**round-trips** it: a known object pose is projected to pixels and fed back through the
same measurement, which must recover the pose to within 10 mm and 6 degrees. That is
the check that was impossible while the arithmetic sat inside the ROS node. Measured
resolution is 1.30 mm/px at the workspace, and worst position error over the test set
is under 9 mm — inside the 14 mm of finger slack it has to feed.

**An already-upright object cannot be gripped by its two ends.** Its ends are its top
and bottom, and the bottom is on the floor. It is now gripped by the left hand alone,
closing on it **sideways** just below its top — which is exactly the pose the left hand
holds after a flip, so carrying and placing are written once and shared. A test asserts
the two paths converge on an identical hold; if they diverged, the paths would meet
with a 90 degree orientation jump between waypoints.

Approaching from above would not work: the hand's approach axis after a flip is
horizontal, so coming down along the object's own axis drives the palm through its top.

**Geometry, all swept rather than guessed.** Objects sit at radius 0.28 m — the only
radius where both motions are reachable, since below 0.27 m the flip runs out of wrist
pitch and above 0.28 m the sideways grasp puts the wrist centre past 0.32 m. The shelf
pedestals are 0.10 m tall, lower than section A's, because placing an object upright
means reaching the pedestal height plus almost the whole object plus room to descend.

Offline checks: **16**, including the perception round trip, the axis-invariance claim,
and body-level clearance in both paths (worst +11.6 mm).
