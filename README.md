> **LEARNING THE CODE: `DEVELOPER_GUIDE.md`.** The whole project, from the 4-DOF first build to the
> four 7-DOF sections, written against the code: every node, module, function and world, what it does
> and why it exists. Appendix A indexes every function in every folder.
>
> **WHAT TO DO NEXT: `tasks/TACTICAL_NEXT_STEPS.md`** — a phased plan (correctness, safety, speed,
> parameters, industry-grade software, hardware, capability), each task with evidence and a
> measurable "done when".
>
> **START HERE: `STORY.md`.** It is the current, maintained account of the whole project —
> where it started at 4 DOF, every fault and fix, the object survey, and the present state.
> `MASS_BUDGET_7DOF.md (the 7-DOF budget; MASS_BUDGET.md is the superseded 6-DOF one)` holds the mass, torque, tipping, power and error-budget analysis.
>
> `PROJECT_STATUS.md` is **superseded** and describes the pre-suction, pre-two-phalanx
> design. Keep it only as history; where it disagrees with `STORY.md`, `STORY.md` is right.

# Dual-Arm Mobile Manipulator

A Kobuki-based mobile robot with two collaborating 6-DOF arms. It surveys a room,
finds everyday objects lying in unstable orientations, picks them up with **both
arms together**, reorients them upright in mid-air, and places them on a shelf.

ROS 2 Jazzy + Gazebo Harmonic.

---

## Read this first

**[`PROJECT_STATUS.md`](PROJECT_STATUS.md)** — the single document that brings a cold
reader up to speed. Robot design and the numbers behind it, the 4 DOF → 6 DOF
justification, the derived requirement chain, and the catalogue of historical failures
with where each is now prevented.

---

## The five sections

Each folder is a **standalone colcon workspace** with its own README, its own world,
and its own offline test suite. They exist separately so that a failure can only have
one home — isolate one unreliable subsystem per section and its symptoms cannot be
confused with another's.

Run them **in this order**. Each inherits its requirement from the one before.

| # | Folder | What it proves | Arms | Base | Offline checks |
|---|---|---|---|---|---|
| A | [`pick-place`](pick-place/) | can grasp two-handed and place on a shelf | move | fixed | 14 |
| B | [`reorient`](reorient/) | can flip an object upright **collaboratively** | move | fixed | 13 |
| C | [`perceive`](perceive/) | can *sense* pose and *decide* place vs flip | move | fixed | 16 |
| D | [`navigate`](navigate/) | can drive and park accurately enough to grasp | **never move** | drives | 11 |
| E | [`final`](final/) | all of it together — the finished system | move | drives | 19 |

Sections A–D each isolate one capability. **E is the only place their interactions
appear**, which is why a failure there is almost certainly one of three couplings —
drift corrupting the next grasp, arm torque slipping the wheels, or driving onto an
object. Each has a specific mitigation, described in `final/README.md`.

`arm.xacro` is **byte-identical across all five folders**: one robot, five behaviours.

---

## Running a section

```bash
cd ~/Desktop/project/<section>

# 1. offline checks first - they need no ROS and no simulator
cd src/*_behavior && python3 test/test_*.py && cd -

# 2. build and launch
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install        # --symlink-install is not optional; a stale
source install/setup.bash            # install cost two wasted debug rounds
ros2 launch <pkg>_gazebo <world>.launch.py
```

Each section ends by printing a **numeric PASS/FAIL block** from its verification
node, scored against Gazebo ground truth. That block, not the video, is the result —
send it rather than a description if something fails.

---

## Status

Sections A, B and C are **verified at body level**: `collision.py` models every link as
a capsule and checks it against the other arm, the floor, the base and the mast. The
earlier suites only checked grasp *points*, which is why they passed while the section
failed. Worst clearance in either section is now +13.8 mm. Sections A, B and C have been through a first
Gazebo run and a full round of fixes; D and E have not yet been revised, so they still
carry the object set and grasp geometry that the run showed to be wrong.

**Nothing has run in Gazebo yet.** Physics, contact, controller tracking and the
camera bridges are unverified in every section. Expect a small round of integration
fixes each; the most likely first issue is `/model_poses` frame naming, which shows up
as `NO POSE RECEIVED`.

---

## Related folders, outside this one

- `~/Desktop/DEV` — the original single-workspace build, superseded. Kept for
  `FIX_LOG_ROUND2.txt` and the two PDFs.
- `~/Desktop/dynamics` — a separate side project: an N-DOF rigid-body dynamics
  library. It includes this robot's arm as `bimanual_arm()`, so it answers what these
  servos must actually deliver (2.17 N·m static at the shoulder, 3.74 N·m with a
  0.5 kg payload).
