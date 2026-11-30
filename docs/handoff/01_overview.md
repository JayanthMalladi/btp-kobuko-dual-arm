# 01. Project overview

## Goal (how it changed)

| Period | Goal | Source |
| --- | --- | --- |
| Sep 2026 | Two arms on a Kobuki that together lift **one object from the floor** (collaborative squeeze). 4 DOF per arm assumed to include the gripper. | `project-files: btp/scope.md` |
| Oct 2026 (D15, 2026-10-05) | Follow the teammate's project: two **7-DOF** arms with grippers and suction that find household objects lying on their side, lift them with both hands, **stand them upright in mid-air** and place them; robot also scans a room and drives to each object. | `project-files: btp/decisions.md` (D15), `project-files: btp/repo_review.md` |
| From 2026-11-24 / 2026-11-25 | Guide meeting plan (A-E): test whether **6-DOF** arms with shared motion info can replace 7-DOF; new tasks **W1 bottle-cap opening** and **W2 desk-drawer opening**; size motors (lab has NEMA23); design a **3D-printed cycloidal gear**; study base-mounted actuators; payload 500 g; no spending. On 2026-11-25 03:37 IST Jayanth abandoned the stand-up/reorient task. | `memory: btp-plan-2026-11-24.md`, `project-files: btp/experiment_log/EXPERIMENT_LOG.md` |

## Team

| Person | Role | Source |
| --- | --- | --- |
| Sree Jayanth Malladi (2301ME48) | Student, owner of this handoff. New to robotics. Sep: literature review and 4-DOF study. Oct: report, budget, verification method, results (per midterm slide 2, which Jayanth was asked to confirm). Nov: directs the experiment loop, types decisions. | report title page; `project-files: btp/presentation/midterm_script_v4.md`; `memory: btp-deck-review.md` |
| Dev Vrath Tewatia (2301ME16) | Teammate, more experienced. Author of the 7-DOF ROS 2/Gazebo code (the GitHub repo); ran the 2026-10-06 Gazebo runs; presented midterm slides 6-8 (joint-count experiment, 7-DOF arm and hand). | `project-files: btp/worklog.md` (2026-10-06), midterm script |
| Dr. Atul Thakur | Guide (supervisor), Dept. of Mechanical Engineering, IIT Patna | report title page |
| Claude (coordinator) | Writes specs, monitors, reviews, writes reports. Not supposed to do experiment analysis itself (Jayanth's feedback 2026-11-25). | `memory: btp-coordinator-role.md` |
| Hermes (coding agent) and a Remote Control (RC) Claude session on Jayanth's PC | Write code, run sims, produce results (Opus lead + Haiku workers). Codex (gpt-6.2-sol) wrote the 29 Nov deck/reports/story site drafts. | `memory: btp-coordinator-role.md`, `memory: btp-exp-i-2026-11-29.md` |

Note: on 2026-09-30 Jayanth said he works alone (`project-files: btp/scope.md`); on 2026-10-02 it became clear the
repo is the teammate's live project, so the project is a two-person team (`memory: btp-github-repo.md`).

## The robot

| Part | Description | Source |
| --- | --- | --- |
| Base | **Kobuki** (TurtleBot2 base): 2.35 kg, radius 0.176 m, wheels at y = +-0.115 m, casters at x = +0.115 / -0.135 m (from Yujin's kobuki_description URDF). Rated payload 5 kg hard floor, 4 kg carpet. Max 0.70 m/s. Battery 14.8 V. Power outputs include 12 V/5 A labelled "arm power supply". Old SLAM code lost. | `project-files: btp/experiments.md` (model), `project-files: btp/literature.md` (verified facts), `memory: btp-reference-casebook.md` (caster source) |
| Sep 4-DOF design (study only) | Per arm: yaw, shoulder pitch, elbow pitch, wrist roll + passive rubber pads; L1 0.12 m, L2 0.14 m; Feetech STS3250/STS3215 servos; 0.40 kg per arm | `project-files: btp/answers.md` |
| Oct 7-DOF design (repo) | Per arm joints `j1` yaw, `j2` shoulder pitch, `j2b` shoulder roll, `j3` elbow, `j4` wrist roll, `j5` wrist pitch, `j6` tool roll; 0.18 m + 0.18 m links; two-finger hands with curling fingertips and suction cups; Dynamixel XM540-W270 class assumed; mast with 2D LiDAR, mast camera and workspace camera. Left hand fingers 6 N effort (grips), right 1.5 N (supports). | `repo: navigate-7dof/src/navigate_description/urdf/arm.xacro`, `project-files: btp/repo_review.md`, report abstract |
| Nov 6-DOF variant | The 7-DOF arm with shoulder roll `j2b` locked (angles 0, +-15, +-30 deg tested; later 5 deg steps) | `project-files: btp/experiment_log/specs/EXP-B_6dof_cap_and_desk.md` |
| Nov actuators (paper design) | NEMA23 (Accu NEMA23-56-3-1.8, in the lab) at the shoulder pitch; NEMA17 + printed cycloidal reduction at other joints. Motor specs were ASSUMED (NEMA23 1.2 N m hold, 0.70 kg; NEMA17 0.45 N m, 0.36 kg). | `memory: btp-plan-2026-11-24.md`, `memory: btp-exp-i-2026-11-29.md` |

**Joint-name warning (inferred):** the repo numbers 7-DOF joints `j1, j2, j2b, j3, j4, j5, j6`. The November motor
work (EXP-D/D2) uses `j0` yaw, `j1` shoulder pitch, `j2` elbow, `j3-j5` wrist (`project-files: btp/experiment_log/specs/EXP-D_motors_and_cycloidal_gear.md`).
So "j1" in EXP-D is the shoulder pitch, which is "j2" in the repo URDF. Check before mapping numbers to joints.

## The tasks

| Task | Definition (stated assumptions) | Source |
| --- | --- | --- |
| Sep floor lift | Boxes 6-18 cm wide, 5-15 cm tall, 0.5 kg, on the floor; both arms squeeze and lift 8 cm | `project-files: btp/experiments.md` |
| Oct stand-up (reorient) | Bottle, can, box lying on a surface; flip 90 deg in two hands and set down upright; in navigate, a 5 m x 5 m room | `repo: navigate-7dof/README.md` |
| W1 bottle cap (Nov) | One arm holds the bottle body, the other unscrews the cap. Bottle 500 ml PET, body 65 mm dia, 200 mm tall, cap 30 mm, 0.55 kg. Cap = revolute joint, break-away torque 0.2 N m used as the design value (sweep 0.2-1.5 N m in EXP-B). 3 turns of 120 deg with regrasp. Pass: cap >= 360 deg, bottle tilt <= 8 deg. | EXP-B and EXP-S specs |
| W2 desk drawer (Nov) | Wide drawer with two handles 0.30 m apart, both hands pull 0.20 m (pass >= 180 mm); drawer friction 10 N (sweep 5/10/20). From 2026-11-28 (EXP-G2) shortened to **0.13 m (pass >= 117 mm)** because a full pull drives the left hand into the robot's own base. | EXP-B, EXP-S, EXP-G2 specs |

## The guide's expectations (research framing)

- Run it as research: **every decision backed by a calculation, a paper or an experiment** (`project-files:
  btp/scope.md`; also acknowledged in the report).
- The guide's original questions (Sep): literature review; base safety rating to payload; link
  dimensions/weight/reach; motors and weight; actuator placement (shoulder vs joints); is 4 DOF enough
  (`project-files: btp/experiment_log/story_site_early_history.md`).
- **Negative results are valid findings.** Jayanth, 2026-11-26 22:18 IST: "we are not looking to make everything work,
  this is a research and a design problem, so if we have enough evidence that it doesn't work, we can disprove it."
  So: state what was tested, the pass rule fixed before results, and why it fails; do not add fix-it loops unless asked
  (`memory: btp-research-framing.md`).
- **Video evidence rule** (2026-11-27): every experiment result must be backed by a clean real-physics simulation
  video, reviewed frame by frame, before it is reported (`memory: btp-video-evidence-rule.md`). See
  [05_trust_and_caveats.md](05_trust_and_caveats.md).
- **No spending:** build only from what the lab has (`memory: btp-plan-2026-11-24.md`).
- Pass rules are fixed **before** results and never loosened by workers (all Nov specs).

## Working rules Jayanth set (apply them)

- Keep markdown logs updated so context can be purged (`memory: btp-scope-answers.md`).
- Explain robotics terms plainly.
- Decisions that change criteria or launch new work must be **typed by Jayanth** (card taps did not count for the
  PC session's permission check) (`memory: btp-results-2026-11-26.md`).
- Nothing from the experiments goes into `D:\prime-agent-harness` (`memory: btp-local-move-2026-11-25.md`).
- Report edits: report only, unless asked; own work cited only as repo [33] (`memory: MEMORY.md`).
