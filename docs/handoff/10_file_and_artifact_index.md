# 10. File and artifact index

## Project shared folder (`project-files: btp/`)

| Path | What it is |
| --- | --- |
| `README.md` | Old start-here index (current-state block is from Sep/Oct) with early artifact links |
| `scope.md` | Sep goal, constraints, Jayanth's scoping answers |
| `decisions.md` | Decision log D0-D15 |
| `experiments.md` | Sep experiment log E2.3-E8.3 |
| `answers.md` | Answers to the guide's 6 questions with evidence (Sep) |
| `literature.md` | 32 sources, verified facts table (Kobuki specs etc.) |
| `worklog.md` | Dated work log 2026-09-30 to 2026-10-07 |
| `repo_review.md` | Review of the GitHub repo at d3ba899 (2026-10-02) |
| `verification_plan.md` | 8-step plan to verify the 7-DOF design (2026-10-05) |
| `handoff/BTP_Handoff_2026-10-05.pdf` (+ `handoff.html`) | Earlier 4-page handoff (problem, solution, blockers) |
| `onboarding/local_workspace_review_2026-11-24.md` | Review of `D:\prime-agent-harness\btp` |
| `experiment_log/EXPERIMENT_LOG.md` | **Coordinator's chronological Nov timeline** (every experiment, decision, correction) |
| `experiment_log/story_site_early_history.md` | Sep-Nov early history facts |
| `experiment_log/specs/EXP-*.md` | Specs: A, B (+ local desk sweep brief), C, D, D2, E, E2, F, V, S, G, G2, H, I |
| `sim/` | Sep MuJoCo/analytic scripts and `results/` (json, csv, figures) |
| `deck/` | Builders for the Sep/Oct decks (`build_slides.py`, `lit_build.py`, `exp_build.py`, `decklib.py`) |
| `guide/` | Oct HTML study pages (standup_guide, tipover, ik_walkthrough, ik_questions, swivel_ik_guide, clearance_cost_example, arm_hand_design, reference_casebook, deck_review, robot_anatomy) |
| `report/BTP_Project_Report.docx` (+ `_preview.pdf`) | Joint B.Tech report rev 4 (2026-10-09): "Design and Simulation of a Bimanual Seven-Degree-of-Freedom Mobile Manipulator for Reorienting Household Objects" |
| `report/rev3_backup/`, `report/v1/` | Older report versions |
| `report/build.js`, `run.sh`, `pages.py`, `generated_figures/`, `drawio/`, `figure_sources.md` | Report build and figure sources |
| `report/gazebo_logs/terminal_logs_2026-10-06.md` | Dev's Gazebo run logs (pick-place, perceive, navigate) |
| `presentation/midterm_deck_v4.html/.pdf/.pptx`, `midterm_script_v4.md/.docx` | Final midterm deck and script (2026-10-09); v1-v3 also present |
| `handoff_md/` | These handoff docs |

## GitHub repo (`repo:`)

| Path | What it is |
| --- | --- |
| `STORY.md` | Main narrative of the 7-DOF project |
| `DEVELOPER_GUIDE.md` | Function-level guide |
| `MASS_BUDGET_7DOF.md`, `mass_budget_7dof.py` | Mass/torque/tip/error budget |
| `tasks/TACTICAL_NEXT_STEPS.md` | Phased task plan (T-numbers) |
| `ERROR_CATALOGUE.txt`, `SESSION/`, `SESSION_HANDOVER.txt` | Fault history and handovers |
| `reorient-7dof/DESIGN_7DOF.md` | Why 7 DOF (section 13: 6-DOF -19.6 mm self, +5.6 mm arm-arm; 7-DOF +2.0 / +38.7 mm) |
| `<section>-7dof/README.md` | Per-section how-to-run and behaviour |
| `<section>-7dof/src/*_behavior/test/` | Offline tests and harness |
| `docs/handoff/` | Destination for these docs (to be added) |

## PC (`PC:`, NOT inspected; paths from memory notes and specs)

| Path | What it is |
| --- | --- |
| `D:\hermes\btp-aws-workspace\README.md` | Workspace description after the AWS move |
| `D:\hermes\btp-aws-workspace\hermes-box\work\EXPERIMENT_LOG.md` | Detailed master experiment log |
| `...\hermes-box\work\results\exp-*\` | Per-experiment results, step notes, CSVs, plots |
| `...\hermes-box\work\results\exp-s\RUN_IN_GAZEBO.md` | How to run the task sims in Gazebo |
| `...\hermes-box\work\results\exp-s\checks\check_gazebo_honesty.sh` | Honesty check script |
| `...\hermes-box\work\results\exp-s\gazebo\W1_plan_diagnosis.md` | Root cause: plans not physically executable |
| `...\results\exp-h\COORDINATION.md` | Plain-language guide to the 3 coordination modes |
| `...\results\exp-i\summary.md`, `exp-g\EXP-G_summary.md`, `exp-g2\summary.md`, `exp-d2\step6.md`, `exp-e2\step7_comparison.md`, `exp-e2\decision-2026-11-26.md`, `exp-f\step5*.md`, `exp-d\motor_assignment.md` | Key result write-ups |
| `D:\hermes\btp-aws-workspace\results\gazebo_videos\` (INDEX.html, run_w1/w2_gazebo.mp4, expg_*, exph_*, expi_*) | All reviewed Gazebo videos and contact sheets |
| `results\deck\deck.html/.pdf`, `results\report\STUDY_GUIDE.md`, `GUIDE_REPORT.md`, `results\story\index.html` | 29-30 Nov deliverables (which `results` folder: verify) |
| `D:\prime-agent-harness\btp\` | Older local project folder (do not write experiment output here; contains `.env` credentials) |

## Published artifacts (all from memory notes or project-files README; private until Jayanth shares)

### Sep-Oct 2026

| URL | What it is |
| --- | --- |
| https://claude.ai/code/artifact/fea774cd-4248-4231-8439-9e502f7de964 | Research plan (Claude Doc, phases 0-7, experiments, decision log), 2026-09-30 |
| https://claude.ai/artifact/6E93n4ScWpht73rFiHSLt9 | Professor design-review deck (32 slides), 2026-09-30 |
| https://claude.ai/artifact/CeuEheZvHCXVjctqafQRuo | Literature review deck (26 slides), 2026-10-01 |
| https://claude.ai/artifact/DtgRjoH8bc8CAXVguioJD3 | Design experiments deck (30 slides), 2026-10-01 |
| https://claude.ai/code/artifact/d59387d5-4d62-4abe-a494-623f968c4219 | Teammate onboarding doc (Sep design loop at a glance) |
| https://claude.ai/code/artifact/c9cfce61-5446-4168-8167-4a9131c5c29b | Design comparison: 4-DOF vs teammate's 7-DOF, 2026-10-02 |
| https://claude.ai/artifact/AqczkWR2Avu9RiwEkpVURW | 17-chapter visual study guide of the repo, 2026-10-05 |
| https://claude.ai/artifact/9q92apAaBx8jnm4xuDP5Uc | Tip-over study page (panel prep) |
| https://claude.ai/artifact/26CZ6qg8qCMwH5fUJNthiZ | IK walkthrough (worked example) |
| https://claude.ai/artifact/WsACWyyZWd4mzY6rFMVnVR | Arm and hand design page (report 2.3.2-2.4) |
| https://claude.ai/artifact/KwkB4cSPp7nConzXAgvyAX | IK questions: closed form vs Jacobian |
| https://claude.ai/artifact/Hwpd5Hak9RkeNYLgYnEdgP | Combined swivel/IK guide (panel answers) |
| https://claude.ai/artifact/8HqVTyWHFw6CChssorowkD | Clearance cost worked example |
| https://claude.ai/artifact/A3bDwFzj5ZtwuzbQJ3Kswb | Reference casebook (42 report references) |
| https://claude.ai/artifact/HHyYJ87zntEc7jsx1sqa7j | Midterm deck review (factual errors) |
| https://claude.ai/code/artifact/980bbbd1-c847-4be9-bce4-adceafbd3bfb | Report cross-question audit |
| https://claude.ai/code/artifact/0b494ab4-fea1-4f42-be6d-bd20ba33ba05 | Hand Design Explained |
| https://claude.ai/code/artifact/ef10f900-c3c6-4b5e-8834-13bba43a7acc | How the Robot's Software Works: A ROS 2 Guide |
| https://claude.ai/code/artifact/4a955f80-f346-4a66-abf2-d975afd07cff | Jayanth's Slides Explained |
| https://claude.ai/code/artifact/f8fafe95-a74c-4e22-8297-917d2cbb81dc | Verification Methodology Explained |
| https://claude.ai/code/artifact/e048d5a6-3658-4c23-b030-86fa223d137d | How the Tests Run Without ROS |
| https://claude.ai/code/artifact/226a4aa4-1f75-4782-8978-13ffce85f6be | Report Chapter 3 Explained (every number in ch. 3) |

### Nov 2026

| URL | What it is |
| --- | --- |
| https://claude.ai/artifact/6bEk9Rz8Q4KRzyWgUt24xA | Action plan doc after the 2026-11-24 guide meeting (8 open questions) |
| https://claude.ai/artifact/UAJiYK21KRzW2KgzepXFdZ | Written report doc requested 2026-11-25 (relation to the later final report not recorded) |
| https://claude.ai/artifact/8WycMo8qPwBXdK2npNBGqv | Interim (27 Nov) then final report "BTP report: experiment loop 25-28 Nov", later extended with EXP-G/G2/H/I sections; trust table. Note: the interim version said cap 12 deg (invalid) |
| https://claude.ai/artifact/1zwqo29rpgeyrQSrKwB4aU | BTP Gazebo videos page (11 videos + "Design changes" section) |
| https://claude.ai/artifact/6mZnHpkbCjWEyHz9a79gpG | Guide deck: experiment loop, 12 slides (2026-11-29) |
| https://claude.ai/artifact/VXYupTHhtAn56HoRvWxv6X | STUDY_GUIDE for Jayanth (Codex-written, checked), 2026-11-29 |
| https://claude.ai/artifact/QnbDqvUaFE7GUx8TLENLyh | GUIDE_REPORT for Dr. Thakur (Codex-written, checked), 2026-11-29 |
| https://claude.ai/artifact/KWfWWGkqCDSw3DjSeDE6bj | Interactive story site Sep to now (13 chapters; hardware chapter added 30 Nov) |
| https://claude.ai/artifact/NzGtBfv8PsHnmLHHNkUBg8 | Open-questions study guide (8 questions), 2026-11-30 |

None of these pages were re-read for this handoff; their content may contain values later corrected (see
[05_trust_and_caveats.md](05_trust_and_caveats.md)).
