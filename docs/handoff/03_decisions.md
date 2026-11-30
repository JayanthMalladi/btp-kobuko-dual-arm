# 03. Decision log

Two sets of decisions exist:
- **D0-D15** (Sep-Oct 2026): official IDs from `project-files: btp/decisions.md`.
- **November decisions** had no IDs in the sources. They are labelled **N1-N22 in this handoff only** so they can be
  referenced. The original wording, date and source are given for each.

## September-October (D-numbers, `project-files: btp/decisions.md`)

| ID | Date | Decision | Reason / evidence | Status now |
| --- | --- | --- | --- | --- |
| D0 | 2026-09-30 | SLAM: rebuild fresh, not recover | User decision (old code lost) | Never executed; superseded by D15 (repo uses LiDAR wall fitting, not SLAM) (inferred) |
| D1 | 2026-09-30 | Payload: 0.5 kg design object; total 2.06 kg vs 4 kg planned (80% of 5 kg). Limits: grip 1.1 kg, tip 1.40 kg | E2.3, E7.2, E8.3 | Superseded by D15 and Nov work (robot now ~13 kg added) |
| D2 | 2026-09-30 | Links L1 0.12 m, L2 0.14 m; shoulders x=+0.10, y=+-0.06, z=0.175 m | E3.1 sweep (5,000 designs) + E6.1 | Superseded by D15 (0.18 + 0.18 m) |
| D3 | 2026-09-30 | Motors STS3250 (yaw, shoulder), STS3215 (elbow, wrist roll) | Torque x 1.5 on continuous rating | Superseded |
| D4 | 2026-09-30 | All motors at the joints | Moving elbow motor saves 4% shoulder torque, +60 g; fails 15% rule (E5.1) | Superseded; question reopened as EXP-E (Nov) |
| D5 | 2026-09-30 | 4 DOF = yaw, pitch, pitch, wrist roll + passive pad (no gripper) | E6.1: 100% at +-5 cm/+-12 deg vs 53-65% for gripper layouts | Never approved by guide (pending item in Sep); superseded by D15 |
| D6 | 2026-09-30 | Python + MuJoCo for design loop | Free, scriptable, contact physics | Still the MuJoCo choice for Nov contact sims (EXP-S), alongside Gazebo |
| D7 | 2026-09-30 | Task: floor pick, both arms squeeze-lift one object | User | Superseded |
| D8 | 2026-09-30 | Side squeeze with pads, force from yaw joints | E6.1 | Superseded |
| D9 | 2026-09-30 | 20x20x1.5 mm aluminium tube links | Deflection 0.07 mm vs 1.3 mm PLA | Superseded |
| D10 | 2026-09-30 | Onboard Pi 5 (or Jetson) + RPLIDAR C1 + RealSense D435, heavy parts at rear, no laptop | Real parts 0.75 kg; laptop uses 95% of budget | Background only |
| D11 | 2026-09-30 | Base stop within +-5 cm, +-12 deg; SLAM to ~50 cm then camera-guided final approach | E6.1 + literature (Thakur 2020, Meng 2024) | Background; repo uses two-camera approach |
| D12 | 2026-09-30 | Separate 12 V supply for servos | E8.2: 4.0-5.8 A holding, up to 6.3 A vs Kobuki 5 A port | Principle still relevant (repo also needs separate actuator battery, `project-files: btp/verification_plan.md` step 7) |
| D13 | 2026-09-30 | Pad friction 0.5 design value | Published 0.5-0.8 | Superseded |
| D14 | 2026-10-02 | Repo = reference only | Repo's 7-DOF case is for flipping, not our task | Reopened same day, superseded by D15 |
| D15 | 2026-10-05 | **Follow the teammate's 7-DOF approach** (repo JayanthMalladi/btp-kobuko-dual-arm). 4-DOF study stays as background and source of hardware checks. | Jayanth's choice after comparison doc (weighted score: merged 4.40, ours 3.95, teammate's 2.70, `project-files: btp/worklog.md` 2026-10-02) | Partly superseded 2026-11-25 (task abandoned; 7-DOF kept as the reference arm) |

Other Oct choices (no D-number): report written as a joint team report under Dr. Thakur, own work cited as repo [33],
keep all 42 references including 16 uncited ones (`memory: MEMORY.md`, `memory: btp-reference-casebook.md`);
apply all audit fixes to report rev 4 (2026-10-09); midterm presenter split.

## November (labelled N1-N22 here)

| ID | Date / time | Decision (original words where available) | Reason / evidence | Source | Status |
| --- | --- | --- | --- | --- | --- |
| N1 | 2026-11-24 | Guide plan A-E: (A) 6-DOF with shared info, (B) bottle cap + desk tasks, (C) motor sizing with NEMA23, (D) printed cycloidal gear + weakest point, (E) base/parallel actuators; payload 500 g | Guide meeting | `memory: btp-plan-2026-11-24.md` | Active |
| N2 | 2026-11-24 | No spending; lab parts only; bearings printed for prototype; industry-standard assumptions where counts unknown | Jayanth | same | Active |
| N3 | 2026-11-24 | Coordinator model: Claude writes specs; Hermes (Opus lead, Haiku workers) codes/tests; lead writes checks; workers cannot edit checks | Jayanth | `memory: btp-coordinator-role.md` | Active (now on PC) |
| N4 | 2026-11-25 03:37 | Abandon pick/reorient/place; goal = 6-DOF in cap and drawer workspaces | Jayanth | `memory: btp-plan-2026-11-24.md` | Active |
| N5 | 2026-11-25 | Desk = two-handle drawer (0.30 m apart), pull 0.20 m; bottle 500 ml PET (assumptions kept) | Jayanth's answers 18:42 IST | `memory: btp-local-move-2026-11-25.md` | Pull later shortened (N17) |
| N6 | 2026-11-25 18:35 | Move whole workspace to PC; delete everything on AWS (done 22:45) | "AWS is way too slow" | same | Done |
| N7 | 2026-11-25 | EXP-C: mesh collision + Gazebo spot check, re-score with same rule, then smallest design change ("you decide, we want 6 DOF") | Capsule model made EXP-A/B clearance meaningless | EXP-C spec | Done; verdict NOT VIABLE |
| N8 | 2026-11-25 | Motors: NEMA23 at shoulder + NEMA17/cycloidal elsewhere; gear also modelled in SolidWorks (Hermes provides DXF/STEP/design table/guide) | Jayanth answer 7 | EXP-D spec | Done (gear later corrected) |
| N9 | 2026-11-25 | EXP-E base actuators: full simulation | Jayanth answer 8 | EXP-E spec | Done |
| N10 | 2026-11-25 | Nothing goes into the main repo `D:\prime-agent-harness` | Jayanth | `memory: btp-local-move-2026-11-25.md` | Active |
| N11 | 2026-11-26 01:34 | Keep **both** gear pin variants for physical testing: (A) steel dowels, (B) printed pins supported both ends ("log both, we can experiment on both") | EXP-D FEA | `memory: btp-plan-2026-11-25-results.md` | Active; but EXP-D2 later found printed pins fail j0/j1/j3 |
| N12 | 2026-11-26 14:05 | "do all three of A b and C": EXP-E2 (A belt + counterweight, B reach limit) and EXP-F (base study) | EXP-E stability gate FAIL | `memory: btp-results-2026-11-26.md` | Done |
| N13 | 2026-11-26 18:44 | Add EXP-F step 3e (larger mast/shoulder geometry sweep) | Typed by Jayanth | same | Done: 0/54 geometries pass |
| N14 | 2026-11-26 22:13 | **Option B**: carry forward V0 (motors at joints) + 225 mm loaded-reach limit, no counterweight. Claude had recommended A. | Jayanth typed "option B" | same; `PC: results/exp-e2/decision-2026-11-26.md` | Active |
| N15 | 2026-11-26 22:18 / 2026-11-27 02:51 | Research framing (negative results valid); add video evidence (EXP-V), then the standing **video evidence rule** (EXP-S) | First clips unconvincing | `memory: btp-research-framing.md`, `memory: btp-video-evidence-rule.md` | Active |
| N16 | 2026-11-27 06:53 | "fix the gear" -> EXP-D2 | Gear geometry error | EXP-D2 spec | Done |
| N17 | 2026-11-27 13:29 | **Scope freeze**, finish the loop, take work to guide; sims must be runnable in Gazebo (worlds + launch + RUN_IN_GAZEBO.md); Gazebo recordings preferred, MuJoCo OK where better | Jayanth typed | `memory: btp-results-2026-11-27.md` | Active (later relaxed by explicit typed requests G, G2, H, I) |
| N18 | 2026-11-27 13:32 | Keep scope frozen, **no hand swap** (hand swap = follow-up for guide) | Card | same | Superseded by N22 |
| N19 | 2026-11-27 23:24 / 23:29 | Wait for both jobs then one final report; Gazebo top priority, checked every 30 min | Jayanth | `project-files: btp/experiment_log/EXPERIMENT_LOG.md` | Done |
| N20 | 2026-11-28 10:46 | "fix the grasp planner" -> EXP-G (only grasp/approach planning changes; hand roles and efforts frozen) | Plans not physically executable | EXP-G spec | Done (partial) |
| N21 | 2026-11-28 21:45 / 21:50 | Drawer pull limited to 13 cm (EXP-G2, pass >= 117 mm); add all three coordination modes, well documented (EXP-H) | "can we make the drawer pull limited to 13 cm?"; "Let's add all three ways to coordinate the arms..." | EXP-G2, EXP-H specs | Done |
| N22 | 2026-11-29 03:17 | "run both": EXP-I hand swap (left 6 N hand turns the cap) and realistic handle-bar friction; labelled DESIGN CHANGE vs frozen baseline | EXP-H showed grip force is the blocker | EXP-I spec | Done; both FAIL narrowly |

## Recommendations made but not decided

- EXP-E step 6: Hermes recommended reach limit + base study; Claude recommended V2 + 0.49 kg counterweight; Jayanth
  chose B (N14) (`memory: btp-results-2026-11-26.md`).
- EXP-H: recommend **take turns (seq)** coordination mode (fastest planning, under 0.1 s) (`project-files:
  btp/experiment_log/EXPERIMENT_LOG.md`).
- Pending decisions for Jayanth / guide are listed in [08_open_questions_and_future.md](08_open_questions_and_future.md).
