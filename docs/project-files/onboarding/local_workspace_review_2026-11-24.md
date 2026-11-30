# Local workspace review (2026-11-24)

Read-only review of `D:\prime-agent-harness\btp` by a Haiku agent. Nothing executed or changed. Paths relative to that folder.

## Layout
- `bimanual_ws/` = the project (git, 1 commit 2026-10-24 by teammate; most new work untracked).
  - `7dof/` four colcon workspaces: pick-place, reorient, perceive, navigate (description / gazebo / behavior packages). Shared modules byte-identical (SHARED_FILES.sha256): ik.py (closed-form 7-DOF IK with swivel psi), collision.py, arm_commander.py, node_base.py, wall_ref.py, motion.py, flip_task.py, choreography.py, verify_node.py; perceive+navigate share vision/detect/looking/perception_node/sense_task.
  - `final_project/` design docs (DESIGN.md, DESIGN_7DOF.md, stories, mass_budget/budget.md committed EMPTY).
  - `results/` (untracked): ARM_ACTUATION_DESIGN.md, ACTUATION_DESIGN_LOG.md, DESIGN_FAULTS.md, SIM_TO_REAL_EXPECTATIONS.md, MUJOCO_*.md (11-23), EXPERIMENT_LOG.md, references.bib (120), demos/ (846 MB AVI + logs).
  - `experiment_log/` EXPERIMENT_LOG.md + HANDOFF.md (2026-11-24, newest; docs only).
  - `report/bimanual_report.tex/.pdf` (11-19) "Actuation Design and Mass Verification of a 7-DOF Bimanual Mobile Manipulator".
  - `decks/physical-design/` content.md + BTP_Physical_Design_Deck.pptx (11-23).
- `btp_local/` POWER_REPORT.md (Phase 5), README copy, docs dump.
- `demo_tools/` run_demo.sh + recorder.py (headless run, AVI with HUD).
- `research/` literature fetch, phase4 mass/tipping JSON, actuator catalog, studyguide.pdf. Contains `.env` (credentials, do not upload).
- `paperCLI/` separate literature CLI tool, not robot code.
- Root: PHASE3_VERIFY.md (11-18), sec*_evidence.txt, LaTeX leftovers, stray file `nul`.

## Pipeline
Gazebo Harmonic server-only (WSL) -> bridge -> spawners in order -> verify_node + task_node.
Navigate: LiDAR wall localisation (room_ref) -> scan 8 headings -> route + approach pose (0.30 m) -> cameras (HSV blobs + silhouette fit -> /targets) -> park -> flip_task.stand_up (one planned parked-to-parked path, DP over psi/wrist branch) -> verify via ground truth -> rescan (max_rounds 3).

## State
Simulation only. All four sections PASS in demo runs 11-17/18 (no slip; reorient tilt 0-1.3 deg, drift 1-2 mm; perception within 1-17 mm). Tests 77/56/26/42 + harness 31/31, 33/33 (not re-run). HANDOFF: Tier 0 done, Tiers 1-3 (MuJoCo ladder) open, no MuJoCo code, no hardware.

## Key numbers
Effort 12 N m joints; fingers 6 N / 1.5 N. Mass: arm actuators 809 g vs 630 g budget; on-board 4.91 kg vs 5.00 kg; payload 0.35 rec / 0.45 max. Tip margin +10.3/+5.5/+3.1 mm at 0.35/0.45/0.50 kg (caster x=0.150). j2 3.1 vs 3.74 N m; spring 2.5 N m; wrist 0.27 vs 0.5 N m. Power 25.5 W worst vs 84 W. Internal force peak 8.1 N. Suction 84.8 N/hand.

## Issues (top)
1. Mass budget arithmetic: items sum 4.93 kg not 4.55; counts the 2.35 kg base against the 5 kg rating (Kobuki 5 kg is likely payload on top of base; check datasheet).
2. Multiline f-string in flip_task.py:247 / pick-place task_node.py:264 fails on Python <3.12.
3. GRIP CHECK "0/2 touching" warnings in every suction demo, runs continue.
4. Stale headers/comments (5-DOF/6-DOF, friction vs suction), docs cite missing files (section READMEs, ERROR_CATALOGUE.txt, results/POWER_REPORT.md).
5. Cost figures inconsistent ($960 / $810 / $660); finger mass 150 g vs 142 g.
6. Tipping model calibrated to the 3 mm anchor (not independent).
7. Lots untracked in git; budget.md committed empty.

## Open items
Bench spring characterisation (j2); confirm mass at build (<=4.9 kg); j2 thermal soak; commit untracked files; approve Approach B Entry 2 (joint damping, 3 criteria); MuJoCo ladder tiers; hardware re-validation list; CyberGear lead time (GIM6010-8 fallback).
