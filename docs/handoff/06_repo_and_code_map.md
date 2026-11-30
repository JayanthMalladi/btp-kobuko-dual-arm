# 06. Repository and code map

There are **three separate code locations**. Only the first is in this GitHub repo.

| Location | Contents | In the GitHub repo? |
| --- | --- | --- |
| A. GitHub `JayanthMalladi/btp-kobuko-dual-arm` | Teammate's 7-DOF ROS 2/Gazebo stand-up project (Sep 2026) | Yes, this repo |
| B. `project-files: btp/sim/` | Jayanth's Sep 2026 4-DOF Python + MuJoCo design scripts | No |
| C. `PC: D:\hermes\btp-aws-workspace\hermes-box\work\` | November experiment code (EXP-A..I branches), results, videos | **No**, PC only |
| D. `PC: D:\prime-agent-harness\btp\bimanual_ws\` | Newer local copy of the 7-DOF workspaces (1 commit 2026-10-24, much untracked) + Nov-19 LaTeX report | No |

## A. The GitHub repo (verified 2026-11-30 at `/home/user/btp-kobuko-dual-arm`)

- Branches: only `main` (local) and `origin/main`. One commit: `d3ba899` "overwrite with new files",
  2026-10-02 13:47 +0530, author JayanthMalladi. 440 tracked files (16 of them `__pycache__` files). No `docs/` folder yet.
- The code is the state reviewed on 2026-10-02 (`project-files: btp/repo_review.md`). It does **not** include the
  2026-10-06 Gazebo fixes, the Oct-Nov local work in `D:\prime-agent-harness`, or any November experiment code (inferred
  from the single commit date).

### Top level

| Path | What it is |
| --- | --- |
| `README.md` | Old top-level README: describes "6-DOF arms" and folders `pick-place/`, `final/` that do not exist; its banner points to STORY.md, DEVELOPER_GUIDE.md, tasks/TACTICAL_NEXT_STEPS.md. Partly stale. |
| `STORY.md` | Maintained narrative: 4-DOF start, faults and fixes per section, object survey, mass budget (sections 1-15, dated 19-28 Sep) |
| `DEVELOPER_GUIDE.md` | ~961 KB guide to every node, module and function |
| `MASS_BUDGET_7DOF.md` + `mass_budget_7dof.py` | 7-DOF mass, torque, tipping, power and error budget (section 18 = 28 Sep recompute). `MASS_BUDGET.md` = superseded 6-DOF budget. Script uses `FRONT, REAR = 0.140, -0.140` (should be 0.115/-0.135, `project-files: btp/verification_plan.md`) |
| `PROJECT_STATUS.md` | Superseded status doc |
| `tasks/TACTICAL_NEXT_STEPS.md` | Phased plan (Phase 0 measure ... Phase 7 capability); task IDs T0.x-T5.x used by the verification plan |
| `SESSION/` (README, SESSION2_HANDOVER.txt, STATE.txt), `SESSION_HANDOVER.txt`, `ERROR_CATALOGUE.txt` | Teammate's session handovers (2026-09-19) and fault catalogue (30+ faults) |
| `update_shared_manifest.py` | Regenerates `SHARED_FILES.sha256` |
| `_fix_b3.py`, `.DS_Store`, `*.zip` | Housekeeping leftovers / duplicate zips of the folders |
| `pick-place-7dof/`, `reorient-7dof/`, `perceive-7dof/`, `navigate-7dof/` | **The four current sections**, each a standalone colcon workspace |
| `pick-place-new/`, `reorient/`, `reorient-new/`, `perceive-new/`, `navigate-new/`, `faster-pick-place/` | Older 6-DOF versions, superseded |

### The four 7-DOF sections

| Section | Folder | Packages | Proves | Offline checks |
| --- | --- | --- | --- | --- |
| A | `pick-place-7dof` | `pnp_behavior`, `pnp_description`, `pnp_gazebo` | Two-handed grasp, place on 0.10 m shelf, fixed base | 77 |
| B | `reorient-7dof` | `reorient_behavior`, `reorient_description`, `reorient_gazebo` | Two-handed 90 deg flip to upright, fixed base | 56 |
| C | `perceive-7dof` | `perceive_behavior`, `perceive_description`, `perceive_gazebo` | Camera finds pose, decides place vs flip | 26 |
| D | `navigate-7dof` | `navigate_behavior`, `navigate_description`, `navigate_gazebo` | Scan 5 m room, drive, park, stand objects up | 42 |

Counts from `project-files: btp/repo_review.md`. Each `<x>_behavior` package is a Python ament package; each
`<x>_description` holds URDF/xacro and `config/controllers.yaml`; each `<x>_gazebo` holds `launch/`, `worlds/*.sdf` and
`models/` (bottle, can, box, plus shelf in pick-place).

### ROS 2 nodes (from `setup.py` entry points)

| Node | Sections | Role |
| --- | --- | --- |
| `task_node` | all | Runs the task: plans waypoints, commands arms/grippers/base, attaches/detaches objects. Built on `node_base.py`. |
| `verify_node` | all | Scores the run from Gazebo **ground truth** poses (`/model/<obj>/pose`, fallback `/world/<world>/pose/info`), triggered on `/verify/run`; prints a numeric PASS/FAIL table |
| `perception_node` | perceive, navigate | Camera image -> object detections (`/targets`, `/targets_far` in navigate) |

Controllers (`config/controllers.yaml`): `joint_state_broadcaster`, `left_arm_controller` and `right_arm_controller`
(JointTrajectoryController, joints `<side>_j1, j2, j2b, j3, j4, j5, j6`), `gripper_controller` (8 finger joints: 4
proximal prismatic + 4 tip revolute). The launch file starts the spawners strictly one after another.

Topics used by `node_base.py` (navigate-7dof): publishes `/cmd_vel`, arm trajectories, gripper commands,
`/verify/run`, `/grasp/<obj>/attach|detach`; subscribes `/odom`, `/joint_states`, `/imu`, `/scan`,
`/model/<robot>/pose` (ground truth, checks only), finger contacts `/contact/<finger>`, wrist F/T `/ft/left|right`.

### Shared Python modules (byte-identical across sections, enforced by `SHARED_FILES.sha256`)

| Module | Purpose (from `repo: navigate-7dof/README.md`, local review) |
| --- | --- |
| `ik.py` | Closed-form 7-DOF IK with swivel angle psi as input |
| `collision.py` | Capsule model of every link vs other arm, floor, base, mast |
| `arm_commander.py`, `motion.py` | Trajectory sending and motion helpers |
| `node_base.py` | Base class for task nodes: ROS I/O, grasp checks, `FRICTION_MU = min(PAD_MU, OBJECT_MU)` (line 78) |
| `wall_ref.py` | LiDAR wall localisation for fixed-base sections |
| `choreography.py`, `flip_task.py` | The two-handed stand-up cycle (DP over psi / wrist branch); shared by reorient, perceive, navigate |
| `vision.py`, `detect.py`, `looking.py`, `perception_node.py`, `sense_task.py` | Camera perception (HSV blobs + silhouette fit, Gauss-Newton) |
| `room_ref.py`, `navigation.py`, `task_node.py` | Navigate only: room wall fit, routes, approach |

### URDF

`<x>_description/urdf/`: `robot.urdf.xacro` (top), `arm.xacro` (macro still named `arm_6dof`, 7 joints, joint effort
12 N m, finger effort default 6.0 N, pad `mu1/mu2` 2.2), `base.xacro` (Kobuki body; casters at x = +-0.15, a known
bug), `mast_sensors.xacro` (LiDAR, cameras), `gazebo_plugins.xacro`, `ros2_control.xacro`. Joint meaning: `j1` yaw,
`j2` shoulder pitch, `j2b` shoulder roll, `j3` elbow, `j4` wrist roll, `j5` wrist pitch, `j6` tool roll
(`project-files: btp/repo_review.md`). The right hand is instantiated with 1.5 N finger effort
(`memory: btp-results-2026-11-27.md`).

### Tests

Per behaviour package: `test/test_*.py` (offline, no ROS), `test/harness.py` (runs the real TaskNode against a fake
robot), navigate also `test/mutate.py` (fault injection, 12 of 13 caught) and `test/render.py`.

## B. Sep MuJoCo sim (`project-files: btp/sim/`)

| Script | Experiment | Output |
| --- | --- | --- |
| `btp_model.py` | Shared constants, tip-over maths, kinematics | - |
| `design_eval.py` | Static design evaluation + motor loop | - |
| `e3_sweep.py` | E3.1 + E4 | `results/e3_sweep_*.csv` |
| `e6_dof.py`, `e_select.py`, `e6_final.py` | E6.1 | `results/e6_*.json`, `e_select.csv` |
| `e2_e5.py`, `e2_e5b.py` | E2.3, E5.1 | `results/e2_e5*.json` |
| `e7_mujoco.py` | E7.2 MuJoCo lift | `results/e7_mujoco.json` |
| `e8_checks.py` | E8.1-E8.3 | `results/e8_checks.json` |
| `make_figures.py` | Figures | `results/fig_*.png` |

(`project-files: btp/sim/README.md`.) Deck builders in `project-files: btp/deck/`; report builder
`project-files: btp/report/build.js` + `run.sh`; report figure scripts `project-files: btp/report/generated_figures/`.

## C. PC workspace `D:\hermes\btp-aws-workspace\` (NOT inspected; from memory notes)

Everything in this section is (unverified, from memory notes) unless a spec names it. Sources:
`memory: btp-local-move-2026-11-25.md`, `btp-coordinator-role.md`, `btp-results-*.md`, `btp-exp-*.md`, specs.

```
D:\hermes\btp-aws-workspace\
  README.md                       copy description (move on 2026-11-25)
  bin\btp-ros                     WSL wrapper (--sim = one Gazebo at a time)
  bin\run-local-exp.sh            experiment runner (Hermes lead per step)
  hermes-box\
    work\                         git repo, all experiment branches (see below)
      EXPERIMENT_LOG.md           detailed master log (source of truth for per-step notes)
      COORDINATION.md             (named in the brief; EXP-H doc is results\exp-h\COORDINATION.md)
      results\
        2026-11-25-exp-b-summary.md, 2026-11-26-exp-d-summary.md, 2026-11-27-exp-c-summary.md
        exp-a\ exp-b\ exp-c\ exp-d\ exp-d2\ exp-e\ exp-e2\ exp-f\ exp-v\ exp-s\ exp-g\ exp-g2\ exp-h\ exp-i\
        exp-s\RUN_IN_GAZEBO.md, exp-s\checks\check_gazebo_honesty.sh, exp-s\gazebo\W1_plan_diagnosis.md
        exp-d\motor_assignment.md, gear\j*.dxf, design_table.csv, solidworks_*.md, print_settings.md
        exp-e2\step7_comparison.md, exp-e2\decision-2026-11-26.md
        exp-h\COORDINATION.md, exp-i\summary.md, exp-g\EXP-G_summary.md, exp-g2\summary.md
      worktrees wt-c, wt-d, wt-e, wt-v, wt-d2 (and 4 earlier stage worktrees)
    hermes-config\                SOUL.md, skills (delegated-eval-loop), lead-guard hooks, logs, config.yaml (key redacted)
    bin\                          ros-box, sim-lock (AWS only, dead)
  ros-gazebo-box\                 bimanual_ws src + git (no build/install/log) + research (copied from AWS)
  results\
    gazebo_videos\                run_w1/w2_gazebo.mp4 + _sheet.png, expg_*, exph_*, expi_*, INDEX.html
    deck\deck.html, deck.pdf      12-slide guide deck
    report\STUDY_GUIDE.md, GUIDE_REPORT.md
    story\index.html              interactive story site
```

Notes: two `results` folders appear in the notes (`hermes-box\work\results\` for experiment outputs and
`D:\hermes\btp-aws-workspace\results\` for videos/deck/report/story). Which one holds deck/report/story is stated only
as "PC results\deck" etc.; verify on the PC. Scripts may still contain `/home/ubuntu` paths from AWS.

### Experiment branches and key commits (from specs and memory)

| Branch | From | Key commits (memory) |
| --- | --- | --- |
| `master` | | |
| `exp-a-6dof-shared` | | 883c175, 1da638d, c625e4c |
| `exp-b-6dof-tasks` | exp-a | |
| `exp-c-real-collision` | exp-b | |
| `exp-d-motors-gear` | exp-b | |
| `exp-e-base-actuators` | exp-b | |
| `exp-e2-tipping-fixes` | exp-e | |
| `exp-f-base-study` | exp-e | |
| `exp-v-videos` | | |
| `exp-s-task-sim` | | |
| `exp-d2-gear-fix` | exp-d | 22438cd, 2749a89, 5d32708 |
| `exp-g-grasp-planner` | exp-s | 5a880dd |
| `exp-g2-drawer-13cm` | exp-g | |
| `exp-h-coordination` | exp-g | 751999b, f0e702c |
| `exp-i-design-change` | exp-h (f0e702c) | 4dd3b31, 6f1962e |

### November code modules named in sources (on PC only)

| Name | What | Source |
| --- | --- | --- |
| `arm_dof: 6\|7` parameter | 6-DOF mode (j2b locked), default 7-DOF unchanged | EXP-A spec |
| `expd/cycloidal_gear.py` | Gear profile (bug phi = pi*t, fixed in EXP-D2) | EXP-D2 spec |
| `expc.pose_report` | Signed surface-distance (mesh) checker | EXP-G2 spec |
| `grasp_mode.py` (`EXPG_GRASP=1`) | Opt-in surface grasp mode written by the RC session | memory `btp-exp-g-2026-11-28.md` |
| `exps/gazebo/` (README section) | Gazebo task drivers; `run_w1.sh`, `run_w2.sh` with `--grasp`, `--coord <mode>`, `--record` | EXP-G/G2/H specs |
| `EXPH_COORD=seq\|lf\|joint` | Coordination mode switch | EXP-H spec |
| `audit/mass_inventory.json` | Mass inventory used by EXP-E/F | EXP-F spec |
| guard hooks `lead-delegate-only.py`, `mark-delegated.py` | Stop the Hermes lead editing code itself | memory `btp-coordinator-role.md` |

## D. `D:\prime-agent-harness\btp\` (reviewed 2026-11-24 by a Haiku agent)

See `project-files: btp/onboarding/local_workspace_review_2026-11-24.md`: `bimanual_ws/7dof/` four colcon workspaces,
`final_project/` design docs, `results/` (ARM_ACTUATION_DESIGN.md, DESIGN_FAULTS.md, MUJOCO_*.md, demos 846 MB),
`experiment_log/HANDOFF.md` (2026-11-24), `report/bimanual_report.tex/.pdf` (11-19), `decks/physical-design/`,
`btp_local/POWER_REPORT.md`, `demo_tools/`, `research/` (**`.env` credentials: never upload**), `paperCLI/` (unrelated).
