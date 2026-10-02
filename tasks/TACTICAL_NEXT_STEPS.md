# Tactical next steps — making the robot correct, safe, faster and industry-grade

A progressive plan: do the phases in order. Each phase makes the next one safe to attempt. The
reason is simple: speeding up a robot whose checks cannot fail, or retuning one that has no
version control, just makes faults harder to find.

Every task below has:
- a **why**, with the evidence behind it: a measured number, or a place in `DEVELOPER_GUIDE.md` §9.7,
  `MASS_BUDGET_7DOF.md` §18 or `STORY.md`;
- the files it touches;
- concrete steps;
- a **done when**, a measurable acceptance test.

Effort: **S** = hours, **M** = a day or two, **L** = a week. Numbers quoted as "now" are the
values in the code on 28 Sep 2026.

**The baseline to beat.** One navigate run (a scan, two stand-ups, a rescan, home) commands **974
s = 16.2 min of simulated motion before tracking lag**, measured by timing the harness.

| phase of the run | arm moves | waits + driving | total | share |
|---|---|---|---|---|
| scans (2 × 8 headings, the arms out and back at each) | 258 s | 83 s | **341 s** | 35 % |
| the flip, 3 segments × 2 objects | 189 s | 0 | **189 s** | 19 % |
| driving (routes, look point, staging) | 68 s | 79 s | 147 s | 15 % |
| leaving the object (9/9) | 88 s | 0 | 88 s | 9 % |
| approach and descent (2/9) | 42 s | 4 s | 46 s | 5 % |
| parking (1/9) | 32 s | 13 s | 45 s | 5 % |
| backing up | 0 | 37 s | 37 s | 4 % |
| lower, settle, lift, yaw, grasp | 62 s | 19 s | 81 s | 8 % |

Gazebo adds each move's convergence wait on top of this (up to 5 s × 78 moves).

---

## Phase 0 — Measure before changing anything (S–M)

**T0.1 Run navigate-7dof in Gazebo once, and keep everything.** *(S)*
- **Why:** it is the only section never run. Every number in this plan is offline until it has
  been.
- **Steps:**
  1. `ros2 bag record -a -o run_nav_01` alongside the launch.
  2. Save the full terminal log and the verify table.
- **Done when:** a bag, a log and a verify table exist for one complete run, and every
  `PERCEPTION CHECK`, `LOCALISATION CHECK` and `PARKED` line has been read against its offline
  value (README, "What to read in the Gazebo log").

**T0.2 Put timing into the log.** *(S)*
- **Why:** the table above is from the harness. Gazebo adds tracking lag and convergence waits
  that only a real run shows.
- **Where:** `node_base.py` (shared). Log `PHASE <name> took N s (sim)` at every phase change, and
  a `TIMING SUMMARY` at the end of `run()`.
- **Done when:** one Gazebo run prints the per-phase breakdown, and it is added to this file as the
  real baseline.

**T0.3 Define the KPIs the project will be judged by.** *(S)*
- **Suggested:**
  - success rate: every object standing and within 30 mm of where it lay, over **20 random
    layouts**;
  - time per object;
  - worst wrist force;
  - worst arm clearance;
  - worst base clearance;
  - number of `***` lines per run.
- **Done when:** a `tasks/KPIS.md` names them and gives today's values.

---

## Phase 1 — Correctness: make every check able to fail (S–M each)

These come from writing the developer guide (`DEVELOPER_GUIDE.md` §9.7). The project's first rule
is that a check which cannot fail is worse than none (STORY §3). Fix them before any speed change,
because the speed changes rely on these checks to say when they have gone too far.

| id | task | where | done when |
|---|---|---|---|
| **T1.1** | `REGRASP HELD` compares against the reference `regrasp()` just re-took. Compare against the reference taken **before** the slip instead. | `node_base.send_pair` / `regrasp` | a harness test that makes an object slip 20 mm sees `REGRASP HELD` fail |
| **T1.2** | Re-send the interrupted leg after a successful regrasp. Today no caller re-issues it, so the cycle skips to the next leg. | `node_base.send_pair`, `move`, `flip_task.stand_up` | after a forced slip stop, the harness sees the same leg sent twice and the cycle finish |
| **T1.3** | `stand_up()` returns True whatever its checks say. Return the result of `check_stands` and the drift check, and make `TASK COMPLETE` say `standing` / `NOT standing`. | `flip_task.stand_up`, `node_base.run` | a harness run with the object forced to tip reports `NOT standing` |
| **T1.4** | The harness's fake contact sensor is always on (`any(...) is not None`). Make contact depend on the finger actually meeting the object. | all four `test/harness.py` | the harness fails when the fingers close away from the object |
| **T1.5** | Two reorient tests read the 7-DOF joints as if there were six: `q[3]`/`q[5]` should be `q[4]`/`q[6]`, and the wrist-pitch test reads `[4]` where it needs `[5]`. | `reorient-7dof/.../test/test_flip.py` | the corrected test reproduces STORY §1 (4/40, 0/40, 96.1°, 159.9°), and fails if the wrist axes are removed |
| **T1.6** | pick-place's travel-pose test checks limits in the 6-joint order. Its `_cycle()` also plans the can at the box's pick yaw. | `pick-place-7dof/.../test/test_task.py` | the limits are in 7-joint order, and the can is at 96° |
| **T1.7** | Image tests skipped without OpenCV count as passes. Count them as SKIPPED. | `test_perceive.py`, `test_navigate.py` runners | the totals read `N passed, M skipped` |
| **T1.8** | No test compares the four manifests with each other. Add one to each suite. | the four suites | changing one manifest fails all four suites |
| **T1.9** | Delete the dead code and fix the stale comments in §9.7 (`check_slip`, `CLEAR_OUT`, `_tool_at`, `full_cycle`, `is_continuous`, the D_MIN / LiDAR-height / friction / `/model_poses` comments, the old package descriptions). | shared files and three `package.xml` files | a grep for every listed name returns nothing; the suites and harnesses pass; the harness output is byte-identical except for the removed log text |
| **T1.10** | Make `*** ` lines real severities: WARN for a degraded state, ERROR for a failed check. Today everything is `info`. | `node_base.log` and callers | `ros2 run rqt_console` can filter the failures |

After Phase 1, run every suite, every harness and `navigate-7dof/.../test/mutate.py`, and extend
the mutation idea to the fixed-base sections (**T1.11, M**). A mutation for each fixed check proves
it can now fail.

---

## Phase 2 — Safety: what a real robot must never do (S–M each)

| id | task | why (evidence) | where | done when |
|---|---|---|---|---|
| **T2.1** | **Limit the base's deceleration**: `<max_linear_acceleration>1.0` on DiffDrive, and ramped software stops. | An instant stop can reach about 8 m/s² against the 4.5 m/s² that pitches the parked robot (MASS_BUDGET §18d). | `gazebo_plugins.xacro` ×4; `navigate task_node.drive_to` / `_stop` | a guard stop from 0.15 m/s keeps the IMU under 1.5°; the guard still stops within its 30 mm |
| **T2.2** | **A command watchdog.** If the task thread dies mid-drive, DiffDrive holds the last command and the base keeps going. Add a heartbeat: zero twist if no fresh command for 0.3 s (`twist_mux` with a timeout, or a small node). | No timeout exists today. | a new node in each launch; or the node's own timer | killing the task node mid-drive stops the base within 0.3 s |
| **T2.3** | **Watch the IMU while driving.** Tilt is only monitored during arm moves (`send_pair`). | Driving is the new load case (§18d). | `navigate task_node.drive_to` | a forced 3° tilt while driving stops the base and logs `***` |
| **T2.4** | **Software reach limit for loaded poses**: refuse any waypoint with a held object's hands beyond 0.45 m forward. | Full extension with the box has 3 mm of tipping margin (§18c). | `collision.solve_path` or `flip_task.plan_cycle` | a test that asks for a 0.48 m loaded pose is refused |
| **T2.5** | **An e-stop topic** (`/estop`, std_msgs/Bool): freeze both arms (`ac.hold`), zero the base, release nothing. Needs a matching reset. | No e-stop exists (MASS_BUDGET §16). | `node_base` | publishing `true` mid-flip freezes everything within one control cycle |
| **T2.6** | **Joint velocity limits for a real arm.** The URDF allows 3.0 rad/s everywhere. Smart servos of the XM540 class manage about 3 rad/s unloaded and far less loaded. Set 1.5 rad/s in the URDF and check that the trajectories respect it. | `arm.xacro`: `velocity="3.0"`. | `arm.xacro`, `arm_commander.joint_traj` | a test asserts no commanded point exceeds the URDF limit |

---

## Phase 3 — Speed: shorten the run without losing a check (M each; one change at a time)

**The method, for every change here:**
1. Change **one** parameter.
2. Run the harness.
3. Run Gazebo **three times**.
4. Keep the change only if every Phase-1 check still passes and the KPIs of T0.3 do not get worse.

The targets add up to about **16 min → about 9–10 min** per navigate run, before T3.10. The biggest two are T3.1 and T3.2.

| id | change | now → proposed | saves (per run, offline) | risk and what to watch |
|---|---|---|---|---|
| **T3.1** | **One look per scan, not one per heading.** Put the arms in the look pose once, turn through the 8 headings, and park at the end. Only allowed when the look-pose reach (0.36 m) plus 0.15 m is clear of every known object and wall. The first scan's surroundings are unknown, so keep today's behaviour for the first heading and use the LiDAR to check the walls. | 16 look moves per scan → 2 | **~220 s (23 %)** | the base turning with arms out; add a harness check that no known object is within 0.5 m during a turn in the look pose |
| **T3.2** | **A faster look move.** It is a 45° joint-space line, taking 8 s at `dt_look` 1.0. | `dt_look` 1.0 → 0.5 | ~175 s: 44 look moves × 4 s (or ~65 s after T3.1) | `ARMS SETTLED` after the look move; the settle gate still holds |
| **T3.3** | **A faster flip**, which is limited by tracking lag (a 0.53 s first-order lag at gain 1.9). Do T4.1 first. | `dt_flip` 2.5 → 2.0 → 1.5 | 38–75 s | `FLIP PROGRESS` off < 5°, `SLIP CHECK` < 5 mm, wrist load < 15 N; revert at the first starred line |
| **T3.4** | **Faster empty-handed moves.** | `dt_grasp` 2.0 → 1.5; `dt_travel` 1.5 → 1.0 | ~40 s | `ARMS SETTLED` at the hover and the grasp; `CENTRING` < 2 mm |
| **T3.5** | **Faster transit driving.** 10 Hz LiDAR fixes at 0.25 m/s are 25 mm apart, which is fine with the carried fix. | `nav_speed` 0.15 → 0.25 m/s; `nav_accel` 0.25 → 0.4 m/s² (still 11× under the tipping deceleration) | ~30 s | `ARRIVED` within 20 mm; drive-guard margins |
| **T3.6** | **LiDAR at 20 Hz**, for the drive loop's fix rate (T3.5). | `update_rate` 10 → 20 | — | CPU; the fit is 1.5 ms per scan |
| **T3.7** | **A coarser heading tolerance for the scan.** The scan does not need the park's 0.23°. | a separate `scan_heading_tol` 0.02 rad (1.1°) | ~15 s (one `face()` pass per heading instead of two) | `SCAN` perception checks stay accurate |
| **T3.8** | **Back up faster**: moving away from an object needs no creep. | backup at 0.10 m/s instead of 0.05 | ~10 s | the base-clearance numbers |
| **T3.9** | **Fewer frames for the far camera.** The scan only has to find objects; the look point re-measures them. | `sense_frames` 5 → 3 for `far` only | ~3 s (marginal; do it last) | `SCAN` fit margins |
| **T3.10** | **Plan the next cycle while the arms move.** The whole-cycle plan is computed synchronously, and the path search takes seconds per cycle. Start it once the object is sensed, in a thread, while the base parks. | synchronous → overlapped | 5–20 s per object (measure in T0.2) | the plan must use the final sensed pose; re-plan if the park moved it by more than 2 mm |

Also in the same spirit:
- **T3.11** cache the IK options between identical cycles;
- **T3.12** skip the second, square-on look when the first bearing is already under 1°. That already
  happens; verify it in the timing log.

---

## Phase 4 — Better parameters and a better control loop (M–L)

| id | parameter | now | proposed | evidence / how to validate |
|---|---|---|---|---|
| **T4.1** | the arm control law | a position interface; `gz_ros2_control` turns error into velocity with one gain (1.9), giving a first-order lag of 0.53 s (STORY §3) | a **velocity command interface only**, with the JointTrajectoryController's own PID (`gains: {p: 10-20, i: 0, d: 0.5, ff_velocity_scale: 1.0}`) | The earlier attempt declared position *and* velocity, which applied two targets to one joint and made tracking worse (STORY §3). The fix is velocity **alone**. Validate on the flip: the worst joint error during `FLIP PROGRESS` should fall below 0.05 rad (from 0.099) |
| **T4.2** | trajectory-controller constraints | `goal_time: 0.0`, `stopped_velocity_tolerance: 0.5` (loose: the controller never reports failure) | `goal_time: 1.0`, a per-joint `goal: 0.02` rad, `stopped_velocity_tolerance: 0.05` | the controller then reports tracking failure itself; see T5.3 |
| **T4.3** | controller `update_rate` | 200 Hz against 1 kHz physics | 500 Hz | tracking; CPU |
| **T4.4** | the gripper interface | `JointGroupPositionController` with a software ramp | the same, plus an effort limit per finger read from the URDF by the node | `GRIP CHECK` stall mm stays 3–9 |
| **T4.5** | real link masses and inertias | `arm.xacro` is 5–10× light (MASS_BUDGET §2) | the part list of MASS_BUDGET §18a: 1.53 kg per arm | Until this is done no dynamic claim holds: tracking, wrist load or the protective-stop thresholds. Expect to retune T4.1 afterwards |
| **T4.6** | the protective-stop thresholds | `force_abort_n` 30, `tilt_abort_deg` 4, derived and never measured | set from the bag of T0.1: 3× the worst normal wrist force seen, and 2× the worst normal tilt | the thresholds match the recorded run |
| **T4.7** | sensor noise | none: the LiDAR and cameras are perfect | LiDAR Gaussian noise σ = 0.01 m; camera noise σ = 0.007 | the harness gains the same noise, and `LOCALISATION CHECK` and `PERCEPTION CHECK` tolerances are re-derived from it |
| **T4.8** | the far camera's trust range | 1.0–2.4 m | keep, but re-measure in Gazebo lighting | the `PERCEPTION CHECK (mast)` errors against the offline 5 mm at 1.6 m |
| **T4.9** | the park tolerances | reach ±10 mm, axis ±5° | reach ±5 mm, axis ±2°, once T0.1 shows the drive holds 1 mm | `PARKED` truly within these |
| **T4.10** | the suction model | a DetachableJoint: an instant, perfect weld | a finite hold force (84.8 N) with a break test, where Gazebo supports it | honest slip data; today the suction cannot fail |

---

## Phase 5 — Industry-grade software (L; do these before the code grows further)

**T5.1 Version control. Do this first of all.** *(S)*
- **Why:** `~/Desktop/project` is not a git repository. The history of this project lives in zips,
  copies (`-new`, `-7dof`) and documents. That is the root cause of the stale-copy fault in STORY
  §12, and of the need for `SHARED_FILES.sha256` at all.
- **Steps:**
  1. `git init`, and a `.gitignore` for `build/`, `install/`, `log/`, `__pycache__/` and `*.zip`.
  2. Commit the four 7-DOF sections as they are, and tag it `v7dof-2026-09-28`.
  3. Keep the old generations in an `archive/` directory, or on a branch.

**T5.2 One shared package instead of four copies and a manifest.** *(M)*
- **Why:** the manifest guards copies; a package removes them.
- **Steps:**
  1. Create `bimanual_core` (an ament_python package) holding the `all`, `flip` and `sense` files.
  2. Each section depends on it, and they all build as one colcon workspace (`src/bimanual_core`,
     `src/reorient_*`, …).
  3. The manifest and `update_shared_manifest.py` are then retired.
- **Done when:** one `colcon build` builds all four sections, and no Python file exists twice.

**T5.3 ROS 2 interfaces the way industry uses them.** *(L)*
- **Arm motion:** the `FollowJointTrajectory` **action** instead of publishing a trajectory and
  polling `/joint_states`. The goal result (with T4.2) reports success or tracking failure, and
  goals can be cancelled, which the e-stop of T2.5 needs.
- **The task itself as an action:** `StandUp.action`, `ScanRoom.action`, `GoTo.action`, so a
  supervisor, or an operator from RViz, can command, preempt and observe it. Today the task is a
  thread started at launch.
- **Frames:** publish `map → odom` from the wall fix (as AMCL does) and use `tf2` for every frame
  change. `_to_base`/`_to_world` then disappear, and RViz shows where the robot believes it is.
- **Lifecycle nodes** for perception and the task: configure (validate parameters), activate, and
  a clean deactivate on the e-stop.

**T5.4 Parameters that cannot be mistyped.** *(M)*
- **Why:** every node uses `automatically_declare_parameters_from_overrides=True` plus
  `param(name, default)`, so a misspelled key silently takes the default. That is the E22/E23
  class of fault ("read but never assigned").
- **Steps:**
  1. Declare every parameter with a descriptor: type, range, description.
  2. Refuse to start on an unknown key or a value out of range.
- **Done when:** a typo in `task.yaml` stops the node at startup with its name.

**T5.5 A behaviour tree for the mission.** *(L)*
- **Why:** navigate's `cycles()` / `cycle()` / the park loop and every recovery (look again, move
  closer, back off and re-approach, the vantage scan) is a behaviour tree written as nested
  Python. `py_trees_ros`, or BehaviorTree.CPP with Nav2's conventions, makes each step a testable
  node, and each recovery an explicit fallback.
- **Done when:** the tree reproduces today's harness logs for the three rooms.

**T5.6 Use the standard stacks where they are better; keep ours where they are not.** *(L, a
decision task)*
- **Navigation:**
  - Nav2 brings costmaps (lying objects as obstacles, from perception), a proper planner and
    controller, AMCL on a room map, and recovery behaviours.
  - Our `room_ref` plus `navigation.py` is small, verified and exactly sufficient for one
    rectangular room.
  - Recommendation: move to Nav2 when the world stops being one known rectangle.
- **Arm planning:** MoveIt 2 brings the general case, but the whole-cycle, two-arm,
  swivel-searching planner here is specialised and verified. Keep it, wrapped as a planner
  plugin or a service, and use MoveIt's collision checking (FCL) as a second opinion in the tests.
- **Localisation:** fuse wheel odometry, the IMU and the wall fix with `robot_localization` (an
  EKF), instead of hand-carrying the last fix forward.

**T5.7 Tests the build system runs.** *(M)*
- **Steps:**
  1. Convert the four custom runners to **pytest**, so that `colcon test` runs them and
     `colcon test-result` reports them.
  2. Add `ament_flake8`/`ament_pep257`.
  3. Add a **launch_testing** integration test that starts Gazebo headless (`gz sim -s -r`), runs
     one section and asserts the verify table.
  4. Add CI (GitHub Actions or GitLab) on the `ros:jazzy` image: suite and harness on every push,
     and the headless Gazebo test nightly.
- **Done when:** a pull request that breaks a shared file is rejected automatically.

**T5.8 Randomised testing.** *(M)*
- **Steps:**
  1. Give the harness a `--random N` mode: N layouts drawn with the world constraints (objects ≥ 1 m
     from walls, ≥ 2 m apart, random axes and states), each run to the end.
  2. Add `hypothesis` property tests for the geometry: IK round trips, `room_ref` from any pose,
     route clearance.
- **Why:** STORY §3 noted that a randomised-yaw trial would have caught the 53° box fault on its
  second attempt.
- **Done when:** 50 random layouts pass offline, and 20 in Gazebo give the KPI success rate.

**T5.9 Observability.** *(M)*
- **Steps:**
  1. Publish `/diagnostics` (diagnostic_updater): the wall-fit rms, perception fit margins,
     wrist loads, tilt and plan clearances.
  2. Write every run's verify table and `TIMING SUMMARY` to a JSON file.
  3. Add a script that compares a run with the previous one, KPI by KPI.
- **Done when:** a regression in any KPI is visible without reading a log.

**T5.10 Split `node_base.py`** (1600 lines) into focused modules: time, grippers and grasp,
checks, localisation, motion, run loop. Keep one `TaskBase` that composes them, with no
behaviour change: the harness output stays byte-identical, as it did for every refactor so far.
*(M)*

**T5.11 A development container.** *(S)*
- **What:** a `Dockerfile` or devcontainer pinning ROS 2 Jazzy, Gazebo Harmonic and the Python
  packages (including NumPy and OpenCV, so the image tests always run).
- **Why:** the laptop that runs Gazebo and the machine the code is written on then run the same
  thing.

---

## Phase 6 — Towards hardware (L)

| id | task | from |
|---|---|---|
| **T6.1** | **Gravity counterbalance spring at each shoulder.** The shoulder needs 4.3–4.9 N·m against 3.53 N·m continuous from an XM540 (MASS_BUDGET §18e). | mandatory |
| **T6.2** | **Payload.** Count the mast, the sensors and the suction: 0.45 kg of headroom, and the 0.50 kg box is 1 % over while held (§18b). Choose a lighter LiDAR, or a mast in carbon tube, or state that the robot never drives holding an object. | mandatory before any heavier object |
| **T6.3** | **A machined metal forearm** (20 mm, §6a), and **j2b calibration** in the zero-finding procedure (Part 2 of the budget). | build |
| **T6.4** | **Real suction:** pump, valve, a pressure sensor per cup. The pressure is the grasp check that contact filtering hides in simulation. | build |
| **T6.5** | **Calibration procedures:** kinematic (true link lengths), both cameras' extrinsics (a checkerboard at the park pose), the LiDAR offset. Today all are assumed exact (MASS_BUDGET §16). | before the first real grasp |
| **T6.6** | **Close the error budget:** measure backlash and calibration error and add them to §18f. The config-driven sections are at 140 % of the ±3 mm pad window at their gate bounds. | before claiming reliability |

---

## Phase 7 — Capability (after Phases 1–5)

- **T7.1 Objects shorter than two hands can hold.** A two-handed grasp needs about 0.14 m of
  object (35 mm in from each end, 40 mm palms, a 30 mm gap). Write down the size envelope
  (it is on hold, see `SESSION/STATE.txt`), then add a size check that refuses what is outside it,
  then a single-arm stand-up for short objects. *(M, then L)*
- **T7.2 Wider objects.** The jaw handles about 90 mm across; 4 of 18 surveyed household objects
  are wider (STORY §7). *(L)*
- **T7.3 Navigate plus pick-place.** After standing the objects up, carry them to a shelf. Every
  primitive exists: pick-place's choreography on `TaskBase`, and the shelf as a fixture. *(M)*
- **T7.4 Low obstacles.** The LiDAR at 0.68 m cannot see the objects; the route planner only knows
  what the cameras saw. Add a depth camera or a low LiDAR, feeding a costmap (T5.6). *(L)*
- **T7.5 Detection beyond colour.** Every object is found by its HSV window, so a second object of
  the same colour, or a coloured floor, breaks it. Add a learned detector (YOLO class), keeping
  `vision.fit()` for the pose. *(L)*
- **T7.6 Rooms that are not one rectangle.** `room_ref` fits a known rectangle; a real room needs a
  map (T5.6, Nav2 with AMCL). *(L)*

---

## If you only have one week

1. **T5.1** git (an hour).
2. **T0.1** and **T0.2**: one Gazebo run of navigate, with timing (a day).
3. **T1.1–T1.8**: every check able to fail (two days).
4. **T2.1** and **T2.2**: the deceleration limit and the watchdog (half a day).
5. **T3.1** and **T3.2**: one look per scan and a faster look move, together about 25 % of the run
   (a day).

Re-run everything and record the new baseline at the top of this file.
