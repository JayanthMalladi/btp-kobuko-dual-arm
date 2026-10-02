# Project Status — Dual-Arm Mobile Manipulator

Written before compacting the working session. Everything structural already lives
in the four section folders; this file captures what existed only in conversation.

---

## 1. Where everything is

| Folder | Section | Scope | Offline checks |
|---|---|---|---|
| `pick-place` | A | fixed base, told where things are, place on shelf | 8 pass |
| `reorient` | B | fixed base, told where things are, collaborative flip | 9 pass |
| `perceive` | C | fixed base, **senses** pose, **decides** place vs flip | 7 pass |
| `navigate` | D | drive and park correctly — **arms never move** | 11 pass |
| `final` | E | **everything — the finished system** | 8 pass |
| `DEV` | — | the original single-workspace build, superseded | — |

Each folder has its own `README.md` with build/run commands, design rationale and
known gaps. `pick-place/HOW_CONFIG_SOLVING_WORKS.txt` explains the offline
verification method. `DEV/FIX_LOG_ROUND2.txt` documents the old build's faults.

**Status: nothing has been run in Gazebo yet.** All claims are geometric and
structural, proven offline. Physics, contact, controller tracking and the camera
bridges are unverified. Expect a round of small integration fixes per section.

---

## 2. The robot (identical in all four folders)

`arm.xacro` is byte-identical across A, B, C and D — one machine, four behaviours.

**6 DOF per arm:** J1 yaw (z), J2 pitch (y), J3 elbow pitch (y), then a spherical
wrist — J4 roll (x), J5 pitch (y), J6 roll (x). The last three axes intersect at
the wrist centre.

| Parameter | Value | Note |
|---|---|---|
| Shoulder mount | x 0.08, y ±0.12, z 0.24 | radius 0.144 m, 33 mm inside the deck |
| Links | L1 = L2 = 0.16, gripper 0.07 | reach 0.32 m (fixed requirement) |
| J1 yaw | ±150° | |
| J2 shoulder | ±115° | bounded by base collision |
| J3 elbow | ±145° | raised from 115°: dead zone 0.174 → 0.096 m |
| J4 wrist roll | ±180° | |
| **J5 wrist pitch** | **±140°** | **the joint that makes the flip possible — it needs 128°** |
| J6 tool roll | ±180° | |
| Base | Kobuki-class, radius 0.1775, deck 0.14 | diff drive |
| Mast camera | 0.42 m, 15° down | range at distance; section D |
| Workspace camera | (0.05, 0, 0.62), 71° down | precise position + axis; sections C, D |

**Control values, validated in the old build's simulation:** tracking gain 1.9,
joint damping 0.7, controller rate 200 Hz. These four plus the waypoint duration
are one coupled set — 1.0 is too slow to converge, 4.0+ saturates the joint
velocity limit and the arm rings. Change them together.

---

## 3. Why 4 DOF → 6 DOF (the answer for the professor)

**One sentence:** a 4-DOF arm can put its hand anywhere in its workspace but can
only *orient* the hand within a single vertical plane, and which plane is not a
free choice — it is dictated by where the hand has to be. Collaborative
reorientation needs both hands' full orientation to follow the object, so it needs
three wrist axes.

**Why it bit us.** Holding an object rigidly with two hands means both position
*and* orientation follow the object's motion:

```
hand position(t) = centre + R(t) · (hand position(0) − centre)
hand rotation(t) = R(t) · hand rotation(0)
```

The second line is what kills 4 DOF. Positions were never the problem — every
hand position in the flip is reachable. The orientations are impossible: to keep a
rigid grip each hand's approach axis must rotate with the object, and a 4-DOF
wrist has no axis to do it with. Concretely, the wrist pitch had to reach **128°**
at the 70° point of the flip while the approach direction was simultaneously
pinned by the arm's own geometry.

**Three concrete failures that trace back to it:**

1. **Gripper orientation was not controllable.** The fingers close perpendicular
   to the arm's plane, so their direction was set by wherever the hand happened to
   be. Objects had to lie at one specific orientation — which is why objects at
   −37° and +42° caused the grasp to land diagonally. Not a bug; a missing degree
   of freedom.
2. **The mid-air flip was geometrically impossible, so we kept approximating it.**
   The old two-phase lift-then-rotate arc existed only because a direct rotation
   was unreachable, and it never produced a truly upright object.
3. **Reorientation collapsed to single-arm**, abandoning the bimanual premise.

**Why 6 and not 5.** Five DOF adds a roll about the approach axis. That frees the
gripper's *spin* — enough to lay the fingers across any object axis, which fixed
grasping — but the approach direction stays trapped in the arm's plane. A 90° flip
needs the approach direction itself to rotate. So 5 DOF fixed grasping and left
reorientation impossible.

**Why 6 costs almost nothing.** The three wrist axes intersect, so IK stays closed
form and decoupled: subtract the gripper length along the approach direction to
get the wrist centre, solve the first three joints with the cosine rule, then
extract the last three from the residual rotation as X-Y-X Euler angles. No
iteration, no numerical solver. Two extra servos, ~110 g each at the wrist, about
0.35 N·m of a 6 N·m shoulder budget.

**Strongest framing for a viva:** 6 DOF is the *minimum* for arbitrary rigid-body
manipulation — three to position, three to orient — which is why essentially every
industrial manipulator has six. The 4-DOF design could translate objects but not
reorient them, and reorientation is the premise of the experiment. And the claim
is not hand-waving: the 36-configuration sweep in
`reorient/src/reorient_behavior/test/test_flip.py` is a repeatable proof that the
collaborative flip is impossible at 4–5 DOF and solvable at 6.

If pushed on the limits: ±145° elbow is what slim links plus a wrist housing can
fold to, and ±140° wrist pitch is conservative — real 6-DOF wrists commonly allow
±180°.

---

## 4. The numbers that chain the sections together

These were each *derived*, not guessed, and each is asserted by a test:

| Quantity | Value | Derived from |
|---|---|---|
| Elbow dead zone | 0.096 m | 145° elbow limit on 0.16 m links |
| Flip feasibility | 36/36 configs | 4 reaches × 3 grips × 3 heights, both arms, 37 samples each |
| Grasp tolerance | 16 mm | bowl: 62 mm opening − 6 mm pad − 40 mm half-width |
| **Perception requirement** | **≈9 mm, 6°** | grasp tolerance minus angle cost |
| Camera resolution | ~1.4 mm/px | 640 px over ~0.9 m at the workspace |
| Grasp window | 0.24–0.28 m, ±40 mm, ±35° | section C |
| **Parking budget** | **±22 mm fwd, ±40 mm lat, ±9°** | what satisfies the grasp window |

The chain: elbow limit → flip feasible → grasp tolerance → perception accuracy →
parking accuracy. Each section inherits its requirement from the one before rather
than inventing it.

---

## 5. The one hard constraint on the whole design

Both hands grip the object's two ends, so **the object's axis must have a lateral
component relative to the direction from the robot to it.** If the axis points
radially — straight at the robot — the two grip points sit at different distances
on the centreline and the arms must cross.

**Rotating the base does not fix this.** That angle is *invariant* under base
rotation. Only moving the base sideways changes it — which is the entire reason
section D exists, and why its goal is "park so the object's axis is tangential"
rather than "drive to the object".

Section C detects and reports this case (±35° window) instead of attempting it.

---

## 6. Section E — BUILT (`final`)

**Scope:** `perceive` (C) plus the navigation layer from `navigate` (D). Objects
out of reach, in mixed states, at angles nothing tells the robot. Full
sense → drive → park → grasp → decide → flip → carry → dock → place cycle.

**The one new piece of geometry:** the CARRY STATION at x 0.22, z 0.30 — where the
object is held while the base drives. E is the first section that drives while
holding something. Pulled in to keep the lever arm on the base small, and 0.20 m
clear of the floor for the longest object, because a dragging object is what
slipped the wheels in the old build.

**How each coupling is handled:**
1. drift corrupting the next grasp -> the approach is refined from a FRESH
   workspace-camera measurement immediately before the hands descend
2. arm torque slipping the wheels -> both critical poses are sensor-closed (grasp
   from the camera, shelf from the LiDAR board); loaded driving runs slower
3. dragging an object -> the carry station's floor clearance, asserted by a test

**Verification:** three criteria at once - on the shelf (A), upright (B), and
shelf-dock spread over three docks (D). The spread metric was checked against the
old build's actual failure poses and returns 2.488 m, correctly failing.

**What E is actually testing:** only the *interaction* effects, because each
subsystem already has its own passing numeric test. That makes any failure in E
necessarily a coupling problem — a short list:

1. **drift from driving corrupting the following grasp** — odometry error on the
   approach leg pushing the object outside perception's 9 mm budget
2. **arm reaction torque slipping the wheels**, corrupting the *next* navigation
   leg
3. **driving onto an object and dragging it** — the coupling that wrecked
   odometry in the old build

**Suggested verification:** the section C criterion (on the shelf AND upright) but
with objects starting out of reach, plus the section D shelf-dock spread across
repeats. A run passes when all three objects are placed and the shelf spread stays
inside tolerance.

**Design decisions already settled for E:** reuse C's task logic and D's
navigation node unchanged; the grasp-target contract is the interface between
them, so neither has to be rewritten.

---

## 7. Historical failures worth not repeating

From the old `DEV` build. Each of these cost multiple debugging rounds and each is
now structurally prevented, in most cases with a regression test:

| Fault | Cause | Where it is prevented |
|---|---|---|
| Arms colliding | both hands sent to the centreline, so both arms reached across it | lateral grasp topology; test asserts each hand stays on its own side |
| Sagging, dragging arms | `position_proportional_gain` left at its 0.1 default | set to 1.9 in the description, with the tuning ladder documented |
| Object tilted in the gripper | weld created *after* the fingers closed, freezing the contact error | weld first, then close to a clearance — in every task node |
| Objects placed metres from the shelf | final pose taken from odometry after ~1 m of drift | shelf dock closes the loop on the sensed LiDAR board |
| Shelf never found | clusters split only on invalid beams, so board + wall merged into a 3.68 m blob | `board_detect.py` splits on range discontinuity; 5 offline tests |
| Collision guard never fired | forward sector sampled index 0, which with `angle_min = −π` is *behind* the robot | sampled around the middle index; guard expressed as bumper clearance |
| Robot drove onto objects | monocular range saturated once the blob clipped the frame | readings flagged `clipped` and discarded; close range handled by the downward camera |
| Objects knocking each other | all placed at the same spot on the shelf | slots separated by rotating in place to 160/180/200° |
| A stale build being debugged | edits to xacro/config not reaching the running robot | always `colcon build --symlink-install`; verify by expanding the xacro, not by reading the source |

---

## 8. Working practices that made the difference

1. **Prove geometry offline before launching.** Reachability, joint limits and
   collision-free topology are all decidable without a simulator. The simulator is
   for physics, contact and control.
2. **Every section ends in a number, not a video judgement.** Each folder has a
   `verify_node` that reads ground truth from Gazebo and prints PASS/FAIL with
   miss distances.
3. **A criterion that cannot fail is worthless** — `navigate` has an explicit test
   that its own success criterion rejects bad poses.
4. **Derive requirements, don't guess them.** Perception's 9 mm accuracy came from
   finger clearance; the parking budget came from the grasp window.
5. **Isolate one unreliable subsystem per section**, so a failure has only one
   possible home. Perception and navigation were deliberately split because their
   symptoms are indistinguishable — a saturating range estimate looks exactly like
   odometry drift.
6. **Keep the interface frozen.** The grasp-target contract (centre, axis, size,
   upright-or-not) is filled from config in A and B, from perception in C, and
   after driving in D. The manipulation code never changed.
