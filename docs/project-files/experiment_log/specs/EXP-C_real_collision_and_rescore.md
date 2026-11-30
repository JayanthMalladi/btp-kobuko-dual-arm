# EXP-C: Real-shape collision check, re-score EXP-B, Gazebo run (make 6-DOF work)

Owner: Hermes on Jayanth's PC (WSL), same architecture as before: Opus 5.5 lead (effort high), Haiku-only workers,
delegated-eval-loop skill, lead writes checks, workers may not edit checks. Spec by the coordinator, 2026-11-25,
from Jayanth's answers: 1a, 2a, 3a, 4 "you decide, we want 6 DOF", 5a.

Workspace: the copied repo in D:\hermes\btp-aws-workspace\hermes-box\work (WSL: /mnt/d/hermes/...; moving it into the
WSL home for speed is fine, record where). New branch exp-c-real-collision from exp-b-6dof-tasks. Do not push.
Do NOT touch D:\prime-agent-harness (Jayanth: nothing into the main repo).

## Why
EXP-A and EXP-B clearance verdicts are meaningless: the capsule model says even the 7-DOF arm collides
(EXP-B: 7-DOF base/mast -112 mm in W1, -162 mm in W2). Reach results were fine (W1 6-DOF 100% coverage, W2 81%).
We need clearance from the real geometry before deciding anything.

## Fixed assumptions (unchanged from EXP-B)
- Desk W2: wide drawer, two handles 0.30 m apart, both hands pull together 0.20 m; F_pull 5/10/20 N.
- Bottle W1: 500 ml PET, cap revolute with T_cap 0.2/0.5/1.0/1.5 N m.
- 6-DOF = j2b locked; lock angles 0, +/-15, +/-30 deg. Same placement grid and planners P0/P1/P2, 7-DOF P0 reference.

## Steps
1. Collision model from real geometry: build an offline checker that uses the URDF/xacro collision meshes
   (convex decomposition if needed, e.g. trimesh + python-fcl or coal/hpp-fcl) for both arms, base, mast, objects, desk.
   Intended grasp contacts (fingers/pads on cap, bottle body, handles) are whitelisted explicitly and listed.
2. Validate the checker before using it: (a) known-colliding and known-free poses agree with Gazebo contact sensors
   on at least 20 poses; (b) report how far capsule vs mesh distances differ per link pair; (c) explain any pair where
   7-DOF still shows contact at its nominal pose (real issue vs bad mesh/whitelist).
3. Re-score EXP-B with the mesh checker: same grid, lock angles, planners, same decision rule fixed before results:
   6-DOF viable for a task if P1 or P2 succeeds at >= 90% of the placements where 7-DOF P0 succeeds, every clearance
   >= 2 mm (excluding whitelisted grasp contacts). Report 5 mm counts and sharing gain (P1/P2 minus P0).
4. If 6-DOF fails a task (goal: we want 6-DOF to work): search for the smallest design change that makes it pass,
   in this order, and report each tried: (a) j2b lock angle finer grid (5 deg steps); (b) robot parking pose / approach
   direction; (c) shoulder mounting offset or yaw on the mast (+/-20 mm, +/-10 deg); (d) task choreography (grasp
   points, pull path, regrasp count). Do not change the decision rule. State clearly what was changed.
5. Gazebo check (headless, WSL) for the best passing 6-DOF config per task, then spot-check the 3 best and 3 borderline
   configs from the sweep for contact agreement. Pass: cap turned >= 360 deg (W1) / drawer >= 0.18 m (W2), no
   unintended contact, object tilt <= 8 deg. Record joint torque peaks and compare with EXP-B offline torques.
6. Write-up: maps per task x DOF x planner (mesh model), capsule-vs-mesh comparison, decision, design change (if any),
   updated torque table (feeds EXP-D), commands to reproduce. Append EXPERIMENT_LOG entry.

## Checks (lead writes before delegating)
- 7-DOF default mode regression suites unchanged (77/56/26/42 + harness).
- Step 2 validation numbers present and agreement >= 90% (else STATUS: BLOCKED with the disagreeing poses).
- Full-grid CSVs for every config; plots regenerate from CSV.
- EXP-A loose ends (32.1 vs 38.7 mm, 31 vs 64 harness count) are OUT of scope (Jayanth: later).

## Outputs
results/exp-c/ (step<N>.md, csv/, plots/, logs/), results/<date>-exp-c-summary.md, EXPERIMENT_LOG entry.
