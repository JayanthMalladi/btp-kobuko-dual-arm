# 07. How to run things

Each command is marked **[seen in source]** (with the source) or **[unverified]**. Nothing here was executed while
writing this handoff.

## Environments

| Environment | Used for | Status | Source |
| --- | --- | --- | --- |
| Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Python 3.12 | The 7-DOF repo sections | Teammate ran it on `pop-os` (Linux) on 2026-10-06 | `project-files: btp/verification_plan.md`, `btp/report/gazebo_logs/terminal_logs_2026-10-06.md` |
| Python 3.12 (not 3.11) | Repo offline tests (3.12-only multiline f-string in `flip_task.py:247` and pick-place `task_node.py:264`) | | `project-files: btp/repo_review.md`, local review |
| Python + MuJoCo + numpy/scipy/matplotlib | Sep design loop (`sim/`) and Nov MuJoCo scenes | | `project-files: btp/sim/README.md` |
| AWS EC2 (Hermes box + ROS2/Gazebo Sim 8.15 box, ap-south-1) | 2026-11-24 to 2026-11-25 | **DELETED 2026-11-25 22:45 IST.** Do not try to use it. | `memory: btp-local-move-2026-11-25.md` |
| Jayanth's Windows PC: Hermes v0.23.2 profile "btp" + WSL (Ubuntu 24.04, python3.12) for ROS 2/Gazebo | All Nov work since 2026-11-25 | Current | `memory: btp-local-move-2026-11-25.md`, EXP-B desk brief |
| CadQuery / FreeCAD, trimesh + python-fcl or coal | Gear STEP export, mesh collision | Named in specs | EXP-C, EXP-D specs |

## How the November experiments were run (workflow)

```mermaid
flowchart LR
  J[Jayanth types a decision] --> C[Claude coordinator writes spec in btp/experiment_log/specs]
  C --> RC[Remote Control Claude session on Jayanth's PC]
  RC --> H[Hermes btp profile: Opus lead, Haiku workers]
  H --> W[Code + sims in WSL, branch per experiment, results/exp-x]
  W --> RC
  RC -->|frame-by-frame video review, honesty checks| C
  C -->|report, log row, artifact| J
```

- Claude (cloud) writes specs, monitors, reviews contact sheets, writes reports; it does not do experiment analysis
  itself (Jayanth's feedback 2026-11-25). From EXP-G on, the RC session also wrote code directly when Hermes workers
  looped (e.g. `grasp_mode.py`). (`memory: btp-coordinator-role.md`, `memory: btp-exp-g-2026-11-28.md`)
- Hermes rules: lead writes objective checks before delegating; workers cannot edit tests/checks (guard hooks);
  max 3 tries; results to `results/<date>-<task>.md`; one Gazebo at a time (sim lock). (`memory: btp-coordinator-role.md`)
- Hermes one-shot task: `hermes -z "PROMPT"` (loads AGENTS.md from cwd; flags `--in DIR`, `-m MODEL`,
  `--usage-file`, `--reasoning xhigh`) **[seen in source: memory btp-coordinator-role.md; checked on AWS Hermes
  v0.23.4, PC is v0.23.2]**. Killing the client does not stop a run; restart the gateway.
- Runner on PC: `bin\run-local-exp.sh`, worktrees `wt-c/wt-d/wt-e` **[seen in memory; usage unverified]**.
- WSL wrapper: `D:\hermes\btp-aws-workspace\bin\btp-ros` with `--sim` for one Gazebo at a time **[seen in memory;
  exact syntax unverified]**.
- The PC's RC permission check accepts criteria changes or launches only when **typed by Jayanth**.

## A. Repo: offline tests (no ROS needed)

```bash
# per section, from the section folder [seen in source: repo navigate-7dof/README.md, verification_plan.md]
cd navigate-7dof/src/navigate_behavior
python3 test/test_navigate.py
python3 test/harness.py
python3 test/mutate.py        # navigate only: fault injection
```

Other sections: `python3.12 test/test_*.py` and `python3.12 test/harness.py` in each `*-7dof/src/<package>/`
(`test_task.py` pick-place, `test_flip.py` reorient, `test_perceive.py` perceive) **[seen in source:
project-files btp/verification_plan.md step 1]**. Expected 77 / 56 / 26 / 42.

## B. Repo: build and launch in Gazebo

```bash
# [seen in source: repo navigate-7dof/README.md and navigate.launch.py docstring]
source /opt/ros/jazzy/setup.bash
cd navigate-7dof
rm -rf build install log
colcon build --symlink-install && source install/setup.bash
QT_QPA_PLATFORM=xcb ros2 launch navigate_gazebo navigate.launch.py
ros2 launch navigate_gazebo navigate.launch.py autostart:=false   # sim and perception only
ros2 topic echo /targets_far     # mast camera measurements
ros2 topic echo /targets         # workspace camera measurements
```

Other sections' launch files: `ros2 launch pnp_gazebo pnp.launch.py` (pick-place, seen in the 2026-10-06 log),
`ros2 launch reorient_gazebo reorient.launch.py` (seen in `project-files: btp/report/figure_sources.md`),
`perceive_gazebo perceive.launch.py` (file exists: `repo: perceive-7dof/src/perceive_gazebo/launch/perceive.launch.py`).
The run ends with verify_node's PASS/FAIL table; that table, not the video, is the result (`repo: README.md`).

Figure helpers (from `project-files: btp/report/figure_sources.md`) **[seen in source]**:
`ros2 run rqt_graph rqt_graph`, `ros2 run rqt_image_view rqt_image_view`,
`xacro src/navigate_description/urdf/robot.urdf.xacro > robot.urdf` then `urdf_to_graphviz robot.urdf`,
`pyreverse -o png -p navigate src/navigate_behavior/navigate_behavior`, `python3.12 mass_budget_7dof.py`.

## C. Sep MuJoCo design scripts

```bash
# [seen in source: project-files btp/sim/README.md and btp/experiments.md]
python3 -m pip install mujoco numpy scipy matplotlib
cd sim
python3 e3_sweep.py      # ~2 min on 4 cores
python3 e7_mujoco.py     # ~10 min
python3 e8_checks.py     # ~1 min
python3 make_figures.py
```

## D. November task sims on the PC (Gazebo, WSL)

**[unverified: flags from specs, not seen on disk]**. One command per task was the EXP-S goal; documentation is in
`PC: hermes-box\work\results\exp-s\RUN_IN_GAZEBO.md` and `results\exp-h\COORDINATION.md` (not inspected).

```bash
run_w1.sh --record                         # W1 bottle cap (EXP-S)
run_w1.sh --grasp --coord seq --record     # EXP-H take-turns mode (also lf, joint)
run_w2.sh --grasp --record                 # W2 drawer, 13 cm pull (EXP-G2)
EXPG_GRASP=1 ...                           # opt-in surface grasp mode (EXP-G)
EXPH_COORD=seq|lf|joint ...                # alternative mode switch (EXP-H spec)
bash results/exp-s/checks/check_gazebo_honesty.sh   # must pass before any result counts
```

Outputs expected per run (EXP-G spec): `run_wX_gazebo.log`, `gazebo_task_wX.json`, `joint_state_wX.csv`, mp4,
12-frame contact sheet `_sheet.png`.

## E. Report and deck rebuilds (Oct)

- Report: `project-files: btp/report/run.sh` (docx-js `build.js`, then `pages.py` fills contents page numbers; needs
  LibreOffice Writer and pypdfium2) **[seen in source: btp/worklog.md]**. Rev 4 was edited directly in the docx, so
  `build.js` may not reproduce rev 4 exactly (`memory: btp-reference-casebook.md` says build.js has the same text; build
  env images were missing).
- Midterm deck: `python3 build_deck.py <out.html>` in `project-files: btp/presentation/` (needs figures at
  `/home/claude/rep/fig`, which no longer exists) **[seen in source: btp/worklog.md 2026-10-07]**; v3/v4 were made with
  scratchpad scripts that are gone.

## F. What a new agent should do first (suggested, inferred)

1. Read [05_trust_and_caveats.md](05_trust_and_caveats.md).
2. Get read access to `D:\hermes\btp-aws-workspace\hermes-box\work` (ask Jayanth) and read its `EXPERIMENT_LOG.md`,
   `results\exp-h\COORDINATION.md`, `results\exp-s\RUN_IN_GAZEBO.md`.
3. Reproduce one known result (for example EXP-I I-2 run 2 drawer 113.7 mm) before changing anything.
4. Follow the standing rules (video evidence, physics honesty, fixed pass rules, typed approvals).
