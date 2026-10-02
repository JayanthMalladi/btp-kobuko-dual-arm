> **CURRENT STATE, 28 Sep — read `DESIGN_7DOF.md`, last three sections, first.** This is the
> 7-DOF, **fully bimanual** reorientation: both hands grip, lift, yaw, flip to 90 deg, lower the object
> to **its surface** and let go together. Every height is measured from the surface the object lies on
> (`surface_z`, 0 = the floor), so a shelf is a config change — up to about 0.14 m at the current reach.
> The IK, planner, localisation and every task primitive are **shared byte for byte with
> pick-place-7dof, perceive-7dof and navigate-7dof**, and the stand-up itself (`flip_task.py`)
> with perceive-7dof and navigate-7dof (`SHARED_FILES.sha256`). Offline: 56 checks; harness passes on the floor and on
> 0.10 m tables. The text below is the original 6-DOF section B README, kept for history.
>
> ```bash
> cd src/reorient_behavior && python3 test/test_flip.py && python3 test/harness.py && cd -
> rm -rf build install log        # URDF, world, config and code all changed
> colcon build --symlink-install && source install/setup.bash
> QT_QPA_PLATFORM=xcb ros2 launch reorient_gazebo reorient.launch.py
> ```

# Section B — Collaborative In-Place Reorientation

ROS 2 Jazzy + Gazebo Harmonic. Second of the sections:

| Section | Scope | Folder |
|---|---|---|
| A | fixed base, pick and place onto a shelf, no reorientation | `pick-place` |
| **B** | fixed base, **collaborative flip to upright, in place** | this one |
| C | + perception (positions from the camera, objects still in reach) | later |
| D | + navigation and docking (objects out of reach) | later |

## What section B does

The base never translates — it only rotates in place. For each object lying on
the floor:

```
face it → hover → both hands descend onto its two ends → weld → close fingers
→ lift to flip height → ROTATE 90° WITH BOTH HANDS → lower → release → withdraw
```

No shelf, no transfer. Each object is stood upright exactly where it lay, so a
failure can only be in the flip.

## Why this is genuinely collaborative

Both hands hold the object's **two ends rigidly through the entire rotation**.
Neither arm could do it alone: one hand on an end cannot rotate the object
without the far end swinging free, and the rotation is produced by the two arms
moving together under a shared grip constraint.

That is only *reachable* because each wrist has three axes. Holding an object
rigidly means position **and orientation** both follow its motion:

```
hand position(t) = centre + R(t) · (hand position(0) − centre)
hand rotation(t) = R(t) · hand rotation(0)
```

Sampling that motion showed a 4- or 5-DOF wrist cannot supply the orientations —
see the section below.

## Build and run

```bash
cd ~/Desktop/project/reorient
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch reorient_gazebo reorient.launch.py
ros2 launch reorient_gazebo reorient.launch.py autostart:=false   # sim only
```

## Success is a number

`verify_node` reads each object's real quaternion from Gazebo and measures the
angle between its long axis and vertical:

```
======================================================================
SECTION B VERIFICATION - is each object UPRIGHT where it started?
======================================================================
  bottle     PASS  tilt   3.2 deg from vertical, drift 0.014 m, height 0.100 m
  can       PASS  tilt   1.8 deg ...
  box        FAIL  tilt  46.0 deg from vertical ... tilt 46 deg > 20
----------------------------------------------------------------------
  RESULT: 2/3 objects standing upright
======================================================================
```

It also checks drift, since flinging an object across the floor could otherwise
satisfy an orientation-only test. Tolerances live in `config/objects.yaml`.

## Offline validation — run before every launch

```bash
cd src/reorient_behavior && python3 test/test_flip.py
```

Nine checks. The headline one is **`test_all_36_flip_configurations`**: it proves
the collaborative flip solves through the *entire* 90° rotation for a grid of
4 reaches × 3 grip separations × 3 flip heights, for both arms — 2664 inverse
kinematics solves in about a second. That sweep is what chose this robot's
geometry, and keeping it as a test means any later edit to a link length, a joint
limit or a mount position names the configuration it broke.

See `../pick-place/HOW_CONFIG_SOLVING_WORKS.txt` for the method.

## The robot: 6 DOF with a spherical wrist

```
J1 yaw (z)   J2 pitch (y)   J3 elbow pitch (y)
J4 roll (x)  J5 pitch (y)   J6 roll (x)      ← axes intersect at the wrist centre
```

| Joint | Limit | Note |
|---|---|---|
| J1 yaw | ±150° | |
| J2 shoulder | ±115° | bounded by base collision |
| J3 elbow | ±145° | raised from 115°: shrinks the dead zone 0.174 → 0.096 m |
| J4 wrist roll | ±180° | |
| **J5 wrist pitch** | **±140°** | **the joint that made the flip possible — it needs 128°** |
| J6 tool roll | ±180° | |

Shoulders at x 0.08, y ±0.12, z 0.24 — mount radius 0.144 m, 33 mm inside the
deck edge so a servo bracket fits. Links 0.16 + 0.16, reach 0.32 m, gripper
0.07 m. Working radius 0.26 m; 0.30 m runs out of reach part-way through a flip.

Because the last three axes intersect, IK stays closed form: find the wrist
centre from the grasp point and the approach direction, solve J1–J3 for that
position, then extract J4–J6 from the residual rotation as X-Y-X Euler angles.
No iteration, no tolerances — a failure is a true geometric impossibility.

**The robot is identical to section A's** (`arm.xacro` and `ik.py` are
byte-identical between the two folders), so the sections describe one machine and
the final integration does not have to redo the kinematics.

## Load-bearing details

1. **The weld is created before the fingers close.** A weld freezes whatever
   relative pose exists when it is made, so closing first nudges the object and
   the error is locked in for the whole flip.
2. **Fingers close to a clearance, not into contact.** The weld holds the object;
   pressing fingers into a body welded to the same palm is a redundant constraint
   and the solver fights itself.
3. **The travel pose is folded inside the base radius** (hand at 0.153 m). The
   base rotates in place, so an extended arm would clip an object on every turn.
4. Control values, validated in simulation: tracking gain 1.9, joint damping 0.7,
   controller rate 200 Hz. These plus the waypoint duration are one coupled set.

## Known gap for the presentation

The grip holds an object at its two ends, so the hand separation must match its
length. Simulation hides a mismatch because the weld is rigid; hardware would
need compliant pads plus current-based grip detection, or a wrist force-torque
sensor. Also, the two-end grip means the *object length* is a hard constraint:
too long and one end leaves the reach envelope mid-flip.

---

## What changed after the first simulation run

Shares all five of section A's fixes (see `../pick-place/README.md`). Two faults were
specific to the flip, and both were invisible to a reachability test because every
hand position involved was perfectly reachable.

**A hand was left underneath the object.** Standing an elongated object up stacks its
two ends vertically, so the two hands finish one above the other. The old sequence
lowered *both*, which put the lower hand 15–30 mm above the floor, directly beneath
the object it was holding. Lowering crushed it into the ground and retracting dragged
it up through the object — the "weird motion just before it is set down" and the
"arms knock it over on retract".

Only `left_palm_link` carries the weld, so the flip now rotates in the direction that
takes the **left hand up** (`FLIP_DIR = -1`), and the sequence gained two steps: the
lower hand opens and withdraws to its own side first, then the upper hand alone lowers
the object until its base rests on the floor — at which point that hand is above the
object, where there is nothing to hit.

**The two arms swapped targets mid-flip.** Left/right used to be decided by whichever
hand had the larger y, re-evaluated at every step. At the top of the flip both ends
lie on the same vertical line, the comparison tipped over, and the arms traded places
in a single waypoint — a **170 mm instantaneous jump**, which is the violent motion in
the video. The assignment is now pinned once at the start and held, so a swap is
impossible rather than unlikely.

Both arms still perform the flip together; only the setting-down changed.

The flip station moved to reach 0.29 m, height 0.30 m, and the grip to 0.36 x length.
Those were **swept** against the collision checker rather than guessed: of 48
combinations only a handful keep every link clear through the whole cycle, and this one
has the largest margin (+13.8 mm). The old 0.26 / 0.22 station put the palm inside the
base circle.

Offline checks: **13**, including three new invariants — the welded hand ends on top,
the arms never swap, and nothing is under the object at release.
