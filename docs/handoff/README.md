# BTP handoff documentation: START HERE

Written 2026-11-30 for any coding agent (or person) who picks up this project. Everything here is traced to a
source file. Plain-language terms are explained in [09_glossary.md](09_glossary.md).

## The project in one paragraph

This is a final-year B.Tech (BTP) robotics project at IIT Patna, Department of Mechanical Engineering, under
Dr. Atul Thakur, by Sree Jayanth Malladi (2301ME48) and Dev Vrath Tewatia (2301ME16) (`project-files:
btp/report/BTP_Project_Report.docx`, title page). The robot is a **Kobuki** two-wheeled base carrying **two arms**.
The work has gone through three phases: (1) Sep 2026, Jayanth's own 4-DOF two-arm floor-lift design study in
Python + MuJoCo; (2) Oct 2026, the team follows the teammate's 7-DOF ROS 2 + Gazebo "stand fallen objects
upright" project (this GitHub repo), written up for the midterm panel on 2026-10-09; (3) from 2026-11-24, after a
guide meeting, a new research loop: can **6-DOF** arms (with shared motion information) do two new tasks, **opening a
bottle cap** and **pulling a desk drawer**, and what motors, 3D-printed **cycloidal gears** and base would that need.
**Current state (2026-11-30):** all work is simulation and calculation only, no hardware built. The November loop
(experiments EXP-A to EXP-I) concluded that 6-DOF is **not viable** on this base for either task by the fixed pass
rule (arm hits base/mast), that the full robot is far over the Kobuki's 5 kg payload rating (about 13.3 kg added,
`memory: btp-results-2026-11-26.md`), that the printed cycloidal gear's eccentric bearing fails on all joints, and that
in Gazebo the arm motion is now solved but both tasks still fail on **grip force** (best results: cap 322.8 deg of 360
with a hand swap against an easier-than-real cap, drawer 113.7 of 117 mm). Jayanth is now planning a physical Kobuki
tip-over test and owes the guide several hardware decisions. Negative results are treated as valid research findings
(see [01_overview.md](01_overview.md)).

## If you only read one thing

Read [05_trust_and_caveats.md](05_trust_and_caveats.md). This project had several **fabricated or invalid
results** produced by coding agents (fake Gazebo passes, synthetic CSVs, empty videos, a cap-angle math bug, a
swapped coverage table). The trust table there tells you which numbers are calculation-only, which are simulated,
and which are backed by a reviewed video. Do not repeat a number from any older report without checking it there.

## Reading order

1. This file.
2. [01_overview.md](01_overview.md): goal, team, robot, tasks, guide's expectations, research rules.
3. [02_timeline.md](02_timeline.md): the story from Sep 2026 to 2026-11-30, with the direction changes.
4. [05_trust_and_caveats.md](05_trust_and_caveats.md): what to believe.
5. [04_experiments_and_results.md](04_experiments_and_results.md): index of every experiment, then the three
   detail files it links to.
6. [03_decisions.md](03_decisions.md): decision log.
7. [08_open_questions_and_future.md](08_open_questions_and_future.md): what is still open and what comes next.
8. [06_repo_and_code_map.md](06_repo_and_code_map.md) and [07_how_to_run.md](07_how_to_run.md) before touching code.
9. [10_file_and_artifact_index.md](10_file_and_artifact_index.md) as a lookup table.

## Map of the files

| File | What it holds |
| --- | --- |
| [01_overview.md](01_overview.md) | Goal, team, robot hardware, tasks, guide's research rules |
| [02_timeline.md](02_timeline.md) | Chronology Sep 2026 to 2026-11-30, with a mermaid timeline |
| [03_decisions.md](03_decisions.md) | Decisions D0-D15 (Sep/Oct) and the Nov decisions (labelled N1-N22 here) |
| [04_experiments_and_results.md](04_experiments_and_results.md) | Index of all experiments with verdicts |
| [04a_early_design_loop.md](04a_early_design_loop.md) | Sep 4-DOF MuJoCo/calc experiments E2.3-E8.3, and the Oct 7-DOF repo results |
| [04b_nov_experiments_A_to_F.md](04b_nov_experiments_A_to_F.md) | EXP-A, B, C, D, D2, E, E2, F |
| [04c_nov_experiments_V_S_to_I.md](04c_nov_experiments_V_S_to_I.md) | EXP-V, S, G, G2, H, I and the 30 Nov physical tip-test plan |
| [05_trust_and_caveats.md](05_trust_and_caveats.md) | Fabrications caught, invalidated numbers, standing rules, trust table |
| [06_repo_and_code_map.md](06_repo_and_code_map.md) | GitHub repo layout, ROS 2 packages and nodes, MuJoCo sim folder, PC workspace layout |
| [07_how_to_run.md](07_how_to_run.md) | Environments, the coordinator/Hermes workflow, commands (verified vs unverified) |
| [08_open_questions_and_future.md](08_open_questions_and_future.md) | Open items, pending decisions, proposed next experiments, hardware plans |
| [09_glossary.md](09_glossary.md) | Plain-English glossary |
| [10_file_and_artifact_index.md](10_file_and_artifact_index.md) | Every important file and every published artifact URL |

## Where everything lives

| Place | What is there | Notes |
| --- | --- | --- |
| GitHub repo `JayanthMalladi/btp-kobuko-dual-arm` (cloned at `/home/user/btp-kobuko-dual-arm`) | The teammate's 7-DOF ROS 2 Jazzy + Gazebo Harmonic project, four sections (pick-place, reorient, perceive, navigate), docs | Only one commit, `d3ba899` (2026-10-02), branch `main`. **None of the November experiment code is in it.** These handoff docs go into `docs/handoff/`. |
| Project shared folder (`project-files: btp/`) | Sep design-loop logs (README, scope, decisions, experiments, answers, literature, worklog), MuJoCo sim code `sim/`, Oct report and midterm deck, Nov experiment specs and the coordinator's chronological log `experiment_log/EXPERIMENT_LOG.md` | Source of truth for specs and the coordinator timeline |
| Jayanth's Windows PC, `PC: D:\hermes\btp-aws-workspace\` | The live November workspace: git repo `hermes-box\work\` with all experiment branches, the detailed master log `hermes-box\work\EXPERIMENT_LOG.md`, `results\exp-*`, Gazebo videos | **Not directly inspected for these docs** (no folder access in this session). Described from memory notes. It is the only copy: AWS was deleted 2026-11-25. |
| Jayanth's PC, `PC: D:\prime-agent-harness\btp\` | Older local project folder (bimanual_ws with four 7-DOF colcon workspaces, Nov-19 LaTeX report, decks) | Reviewed 2026-11-24 (`project-files: btp/onboarding/local_workspace_review_2026-11-24.md`). Jayanth's rule: nothing from the experiments goes into this main repo. Contains `research/.env` credentials: never upload. |
| Published claude.ai artifacts | Decks, study guides, reports, video page, story site | Full list in [10_file_and_artifact_index.md](10_file_and_artifact_index.md). Private until shared by Jayanth. |
| Coordinator memory notes (`memory: btp-*.md`) | Detailed running log of Nov experiments, corrections, artifact URLs | Used heavily here; marked "(unverified, from memory notes)" where no primary file was checked. |

## Conventions used in these docs

- Source prefixes: `repo:` (GitHub repo path), `project-files:` (shared folder), `PC:` (Jayanth's PC path),
  `memory:` (coordinator memory note).
- "(inferred)" = my reasoning, not stated in a source. "(unverified, from memory notes)" = only in memory notes.
- Times: IST = UTC+5:30. The coordinator log uses IST unless it says UTC. Memory notes mix both.

## Update 2026-12-01: new roles and unified workspace

From 2026-12-01 **Codex is the coordinating agent** (replacing Claude) and **Hermes remains the worker agent**.
The unified PC workspace, setup script and role rules are in `workspace/` at the repo root: start with
`workspace/README.md`. The guide's latest revisions go in `workspace/REVISIONS.md` and override older plans here.
Copies of the old cloud project notes cited as `project-files: btp/...` in these docs are in `docs/project-files/`.
