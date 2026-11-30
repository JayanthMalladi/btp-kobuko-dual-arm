# Review of the GitHub repository `JayanthMalladi/btp-kobuko-dual-arm`

Reviewed 2026-10-02 at commit d3ba899 ("overwrite with new files"). Read-only clone; nothing was changed in the repo.

## What the repo is

The earlier simulation project. Its own documents date from 19 to 28 Sep 2026, which is before the research loop in this folder started on 30 Sep. It is a ROS 2 Jazzy + Gazebo Harmonic project: a Kobuki-class base with two arms that find household objects lying on their side, pick them up with both hands, **stand them upright in mid-air** and place them on a shelf.

| Folder | What it does | Status |
| --- | --- | --- |
| `pick-place-7dof` | Fixed base, two-handed grasp, place on a 0.10 m shelf | 77 offline checks pass |
| `reorient-7dof` | Fixed base, two-handed flip to upright | 56 pass |
| `perceive-7dof` | Fixed base, camera finds pose, decides place or flip | 26 pass |
| `navigate-7dof` | Drives in a 5 m room, parks, stands objects up | 42 pass |
| `*-new`, `reorient`, `faster-pick-place` | Older 6-DOF versions | Superseded |
| `*.zip` | Copies of the folders above | Duplicates |

Checks were run here with Python 3.12 (the version ROS Jazzy uses). Under Python 3.11 one file (`flip_task.py` line 247) is a syntax error because it uses a 3.12-only f-string; that is why the 3.11 run shows harness failures.

Start-here docs in the repo: `STORY.md` (the maintained narrative), `MASS_BUDGET_7DOF.md` + `mass_budget_7dof.py`, `tasks/TACTICAL_NEXT_STEPS.md`, `DEVELOPER_GUIDE.md` (13,100 lines). `README.md` and `PROJECT_STATUS.md` are out of date (they describe 6 DOF and name `pick-place/` and `final/` folders that are not in the repo).

The repo says: "Nothing has run in Gazebo yet" for most sections; `STORY.md` records one confirmed Gazebo run of the 6-DOF reorient (2/2 upright, 23 Sep).

## How it differs from our current design

| | Repo (7-DOF) | Our research loop (this folder) |
| --- | --- | --- |
| Task | Stand lying objects upright, place on shelf; navigate a room | Pick a box off the floor with both arms together |
| Joints per arm | 7: yaw, shoulder pitch, shoulder roll, elbow, wrist roll, wrist pitch, tool roll, plus a 2-finger gripper and suction cups | 4: yaw, shoulder, elbow, wrist roll, plus rubber pads |
| Links | 0.18 m + 0.18 m | 0.12 m + 0.14 m |
| Motors | Dynamixel XM540-W270 class, about $5,680 for the pair | Feetech STS3250 / STS3215 |
| Mechanism mass | 3.81 kg (arms, 14 actuators, structure) + 0.74 kg mast, sensors, suction | 0.80 kg arms + 0.75 kg equipment |
| Object | 0.35 to 0.50 kg bottles, cans, box | 0.5 kg boxes 6 to 18 cm wide |
| Payload use | 5.05 kg of the 5 kg rating with the box held | 2.06 kg of a 4 kg (80%) planning limit |
| Shoulder torque | 4.9 N·m needed vs 3.53 continuous; needs a counterbalance spring | 0.80 N·m on a 1.57 N·m rated motor |

The two are different projects in goal, not just in numbers. The repo's case for 6-7 DOF is sound **for its task**: rotating an object 90° while both hands hold it needs three wrist axes (its own test shows 4 DOF solves 0 of 40 flip poses). Our task never rotates the object, so that argument does not apply to us; our 4-DOF case rests on E6.1 (base-error tolerance) instead.

## Problems found in the repo

1. **Kobuki caster positions are wrong.** The repo's URDF puts the casters at x = ±0.15 m (`*/src/*_description/urdf/base.xacro` line 131) and its mass budget uses a ±0.140 m support polygon. The Kobuki's own URDF (literature.md, verified) has the front caster at +0.115 m and the rear at -0.135 m. The front edge is what matters for tipping forward, so every forward tipping margin in the repo is about 25 mm too generous:
   - "full extension, box held": +3.1 mm in the repo becomes about -22 mm, so **the robot would tip**.
   - "stand-up worst waypoint": +48 mm becomes about +23 mm.
   - The braking limits (2.73 m/s² at stand-up) also drop.
   (Inferred by shifting the edge 25 mm; not re-simulated.)
2. **Over the payload rating.** Its own script shows 5.05 kg on a 5 kg rating with the box held, no margin, and 4 kg would apply on carpet.
3. **Shoulder motor does not close** without a counterbalance spring (4.9 vs 3.53 N·m).
4. **Link masses in the simulation are 5 to 10 times too light** (the repo says so itself), so Gazebo physics results would not transfer.
5. Housekeeping: duplicated folders and zip copies, a `.DS_Store`, a one-off `_fix_b3.py`, stale README.

## What is reusable for our next phase (SLAM + camera approach)

- `navigate-7dof`: wall-fit localisation, approach geometry, the "blind zone" analysis between the mast and workspace cameras, and its tests. Our D11 needs exactly this (SLAM to about 50 cm, camera for the last stretch).
- `perceive-7dof`: silhouette-based pose fitting and the lesson that a test must not generate its input from the model it tests.
- Practices worth keeping: geometry proven offline before simulating; every run ends in a numeric PASS/FAIL from ground truth; keep the budget calculation as a script next to the numbers.
- The object survey in `STORY.md` §7 (18 household objects with sizes) is a useful input if the guide wants household objects instead of boxes.
