# 02. Timeline, Sep 2026 to 2026-11-30

Times are IST unless marked UTC. The most detailed sources are `project-files: btp/worklog.md` (Sep-Oct),
`project-files: btp/experiment_log/EXPERIMENT_LOG.md` (Nov, coordinator table) and the memory notes. The detailed
per-step Nov log is on the PC (`PC: D:\hermes\btp-aws-workspace\hermes-box\work\EXPERIMENT_LOG.md`, not inspected).

## Big picture

```mermaid
timeline
    title BTP direction changes
    Sep 2026 : Teammate's 7-DOF repo docs written (19-28 Sep)
             : 30 Sep Jayanth's 4-DOF floor-lift study, Python + MuJoCo, decisions D0-D13
    Oct 2026 : 2 Oct repo reviewed, D14 reference only
             : 5 Oct D15 follow teammate's 7-DOF ROS2/Gazebo repo
             : 5-9 Oct report, midterm deck, 6 Oct Gazebo runs
             : 9 Oct midterm panel
    Nov 2026 : 24 Nov guide meeting, plan A-E (6-DOF, cap + drawer, NEMA23, cycloidal gear, base actuators)
             : 24 Nov AWS coordinator + Hermes setup, EXP-A
             : 25 Nov stand-up task abandoned, EXP-B, workspace moved to PC, AWS deleted
             : 25-27 Nov EXP-C, D, E, E2, F, V, S, D2
             : 27 Nov video rule, fabrications caught, scope freeze
             : 28-29 Nov EXP-G, G2, H, I, cap-angle bug
             : 29-30 Nov guide deck, reports, story site, open-questions guide, tip-test plan
```

## Phase 1: September 2026, Jayanth's own design study

| Date | Event | Source |
| --- | --- | --- |
| 19-28 Sep | The teammate's repo docs are dated in this range (7-DOF stand-upright project; its STORY.md starts from a 4-DOF arm that "was the wrong shape") | `project-files: btp/repo_review.md`, `repo: STORY.md` |
| 2026-09-30 | Research plan written (Claude Doc, phases 0-7). Jayanth's scoping answers: no deadline, start fresh (ignore old sim and SLAM), floor objects, both arms lift one object, 4 DOF includes gripper, no hardware, works alone. Python + MuJoCo chosen (D6). | `project-files: btp/scope.md`, `project-files: btp/worklog.md` |
| 2026-09-30 | Literature pass (32 sources, 16-robot table). Design loop 1: E2.3, E3.1, E4, E5.1, E6.1, E7.2, then E8.1-E8.3 checks. Result: 4 DOF enough if 4th joint is wrist roll + pads. Decisions D0-D13. Professor deck built. | `project-files: btp/answers.md`, `btp/decisions.md` |
| 2026-10-01 | Literature deck (26 slides) and design experiments deck (30 slides); teammate onboarding doc | `project-files: btp/worklog.md` |

## Phase 2: October 2026, following the teammate's 7-DOF repo

| Date | Event | Source |
| --- | --- | --- |
| 2026-10-02 | Repo reviewed at `d3ba899`: 77/56/26/42 offline checks pass on Python 3.12. Caster bug found (x = +-0.15 vs real +0.115/-0.135). D14: repo is reference only. Same day Jayanth says it is his teammate's live project; comparison doc written; D14 reopened. | `project-files: btp/repo_review.md`, `btp/worklog.md` |
| 2026-10-05 | **D15: follow the teammate's 7-DOF approach.** 17-chapter repo study guide; handoff PDF; verification plan; first report draft (38 pages) | `project-files: btp/decisions.md`, `btp/worklog.md` |
| 2026-10-06 | Report rev 2 and rev 3 (joint team report under Dr. Thakur). Dev ran pick-place, perceive and navigate in Gazebo: pick-place verify 1/3, perceive 3/3 upright, navigate 2/3 (first navigate run ever). | `project-files: btp/worklog.md`, `btp/report/gazebo_logs/terminal_logs_2026-10-06.md` |
| 2026-10-07 | Midterm deck (14 slides) built and restyled | `project-files: btp/worklog.md` |
| 2026-10-08 | Panel study pages (tip-over, IK, arm/hand, swivel, clearance cost), reference casebook, deck review; overclaim risks found; deck v3 with fixes | `memory: btp-panel-prep-guides.md`, `memory: btp-deck-review.md`, `memory: btp-reference-casebook.md` |
| 2026-10-09 | Deck v4 (presenter split: Jayanth 1-5 and 9-14, Dev 6-8), report rev 4 with ~30 audit fixes. **Midterm panel.** | `memory: btp-deck-review.md`, `memory: btp-reference-casebook.md`, `project-files: btp/presentation/midterm_script_v4.md` |
| 2026-10-24 | Local bimanual_ws has one commit by the teammate on this date (most later work untracked) | `project-files: btp/onboarding/local_workspace_review_2026-11-24.md` |
| 2026-11-17/18/19 | Local workspace: all four sections pass in demo runs (11-17/18); LaTeX report "Actuation Design and Mass Verification of a 7-DOF Bimanual Mobile Manipulator" dated 11-19 | same review file |

Gap: no project-files or memory record covers 2026-10-10 to 2026-11-23 except the local workspace review. What the
team did then is only visible on the PC (`D:\prime-agent-harness\btp`), not inspected.

## Phase 3: November 2026, the 6-DOF research loop

| Date and time | Event | Source |
| --- | --- | --- |
| 2026-11-24 | Local workspace reviewed. **Guide meeting: new plan A-E.** Constraint: no spending. Coordinator role set up: Claude writes specs, Hermes codes and tests on two AWS boxes (ap-south-1). EXP-A launched. | `memory: btp-plan-2026-11-24.md`, `memory: btp-coordinator-role.md` |
| 2026-11-25 03:37 | Jayanth abandons the pick/reorient/place task; goal = 6-DOF in cap and drawer workspaces. EXP-A closed after step 2. EXP-B spec. | `memory: btp-plan-2026-11-24.md` |
| 2026-11-25 10:16 UTC | EXP-B done: NOT VIABLE by rule but clearance gate meaningless (7-DOF fails it too) | `memory: btp-plan-2026-11-25-results.md` |
| 2026-11-25 18:35 | Workspace moved from AWS to PC `D:\hermes\btp-aws-workspace` ("AWS is way too slow") | `memory: btp-local-move-2026-11-25.md` |
| 2026-11-25 19:52 | Runs moved to Jayanth's Windows Hermes, profile "btp"; WSL wrapper `bin\btp-ros`. EXP-C and EXP-D launched 14:22 UTC. | same |
| 2026-11-25 22:45 | **AWS fully deleted** (instances, disks, security group, IAM role, key pair) | same; `memory: MEMORY.md` says ~17:15 UTC, consistent |
| 2026-11-25/26 | EXP-D motors and gear; EXP-E base actuators; EXP-C mesh collision | `memory: btp-results-2026-11-26.md` |
| 2026-11-26 14:05 | "do all three of A, B and C": EXP-E2 + EXP-F | same |
| 2026-11-26 22:13 | Option B chosen (V0 + 225 mm loaded-reach limit) | same |
| 2026-11-26 22:18 | Research-framing rule; EXP-V (videos) spec | `memory: btp-research-framing.md` |
| 2026-11-27 02:51 | **Video evidence rule**; EXP-S spec; EXP-V clips withdrawn | `memory: btp-video-evidence-rule.md` |
| 2026-11-27 | Gear geometry error found -> EXP-D2 ("fix the gear", 06:53). EXP-F done (analytic). EXP-S 369 deg fake pass rejected (05:10 UTC). EXP-S step 2 honest FAIL (10:34 UTC). Scope freeze (13:29). Gazebo fabrications caught (17:55-18:22 UTC). First real Gazebo runs and videos (19:01-22:00 UTC). Root cause: plans not physically executable (~22:20 UTC). EXP-D2 done (22:50 UTC). | `memory: btp-results-2026-11-27.md`, `memory: btp-results-2026-11-27b.md` |
| 2026-11-28 ~04:40 | Final report (25-28 Nov) delivered as Claude Doc | `project-files: btp/experiment_log/EXPERIMENT_LOG.md` |
| 2026-11-28 10:46 | "fix the grasp planner" -> EXP-G (done partial ~14:30) | same |
| 2026-11-28 21:45 / 21:50 | EXP-G2 (13 cm drawer pull) and EXP-H (three coordination modes) | same |
| 2026-11-29 00:15 | EXP-H done: coordination PASS x3 (with fingertip fix), cap task FAIL on grip | same |
| 2026-11-29 ~00:55 | Correction: EXP-C coverage numbers had been swapped | same |
| 2026-11-29 03:17 | "run both" -> EXP-I (hand swap, handle friction) | same |
| 2026-11-29 ~07:40 | **Cap-angle measurement bug** found: all cap angles EXP-S to EXP-I invalid; re-runs | same |
| 2026-11-29 ~15:30 | Corrected paperwork published | same |
| 2026-11-29 16:11-17:45 | Guide deck (12 slides), study guide, guide report, story site (Codex drafts, coordinator-checked) | same |
| 2026-11-30 13:20 | Story site hardware chapter; open-questions study guide | same |
| 2026-11-30 (UTC 08:45-09:15) | Motor specs flagged as assumed; Jayanth plans a physical Kobuki tip test with a 2 kg load on a stick; predicted tip distances given | `memory: btp-exp-i-2026-11-29.md` |

The full Nov row-by-row table is in `project-files: btp/experiment_log/EXPERIMENT_LOG.md`; experiment details are in
[04_experiments_and_results.md](04_experiments_and_results.md).

## Infrastructure changes (important for a new agent)

1. **Until 2026-11-24:** work in the claude.ai project folder and on the teammate's machine (Gazebo logs show
   `devv@pop-os`, `project-files: btp/report/gazebo_logs/terminal_logs_2026-10-06.md`).
2. **2026-11-24 to 2026-11-25:** two AWS EC2 boxes (Hermes box t3.small; ROS 2 Jazzy + Gazebo Sim 8.15 box t3.large),
   reached via a Remote Control session on Jayanth's PC (`memory: btp-coordinator-role.md`).
3. **From 2026-11-25:** everything on Jayanth's PC, `D:\hermes\btp-aws-workspace`, Windows Hermes profile "btp",
   ROS 2/Gazebo in WSL. **AWS no longer exists.** Any script path `/home/ubuntu/...` is stale
   (`memory: btp-local-move-2026-11-25.md`).
