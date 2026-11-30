# EXP-E2: Carry forward both tipping fixes (A: belt layout + counterweight, B: reach limit)

Owner: Hermes on Jayanth's PC, btp profile (Opus lead high, Haiku workers, lead-written checks, guard on).
Spec by the coordinator, 2026-11-26, from Jayanth: "do all three of A, B and C" (A and B here; C is EXP-F).
Branch exp-e2-tipping-fixes from exp-e-base-actuators (with audit + step 6 commits). Do not push.
Do NOT touch D:\prime-agent-harness. Low priority behind EXP-C (max 2 workers, EXP-C gets the Gazebo lock first).

## Inputs (audit-corrected, do not recompute unless a check fails)
EXP-E step 6: no variant passes the stability gate. V2 (elbow + wrist-pitch motors at the shoulder, belt/cable)
worst margin -8 mm, fixed by 0.49 kg at (-0.13, 0, 0.13) m. V0 (motors at joints) reach limit 225 mm rules out
140/152 poses. Tasks need up to ~418 mm reach. EXP-D motors and gears; EXP-C step 3 results (6-DOF collision).

## Option A: V2 + counterweight, made buildable
1. Transmission detail for the moved joints (elbow j2, wrist pitch j3): belt type (GT2/HTD class), pulley teeth,
   belt length, tension, idlers, routing past the shoulder joints, and whether the EXP-D cycloidal gear stays at the
   motor (shoulder) or moves to the joint. Recompute joint torque/SF with belt efficiency and the gear location chosen.
2. Coupling: belt-driven joints are coupled to the joints they pass through; give the motor-command compensation
   (joint = f(motor angles)) and check it in MuJoCo against the URDF.
3. Counterweight: exact mass and mounting (low on the rear deck), using lab material where possible (steel plate,
   spare batteries as ballast is preferred: say if the 12 V servo battery can serve). Re-run the 152-pose stability
   check with the final mass layout; pass = margin >= 0 mm everywhere, report +20 mm count.
4. Update the parts: list what changes in the EXP-D SolidWorks handoff (motor brackets at the shoulder, pulleys,
   belt tensioner, counterweight bracket) and generate STEP/DXF for the new parts plus design-table rows.

## Option B: V0 with a loaded reach limit, made usable
5. Define the loaded working envelope for V0 (reach limit 225 mm, or the largest limit with margin >= 0 mm),
   as a joint-space/Cartesian constraint usable by the planner. Implement it as an opt-in planner constraint
   (default off) and test it.
6. Report which W1/W2 placements and task phases remain feasible under the limit (link to EXP-B/EXP-C placement grid),
   and what the robot must do instead (drive closer, carry close to the body and extend only when unloaded).

## Compare
7. One table: A vs B on mass, tip margin, task coverage (placements), parts to build, control complexity, risks.
   No new selection rule: present both, Jayanth decides.

## Checks (lead writes first)
- A: 152-pose stability all >= 0 mm with final masses; belt-coupled joints match URDF within 0.5 deg in MuJoCo;
  every new part re-imports (STEP/DXF).
- B: constraint off = identical planner output to before (regression); constraint on = no loaded pose with margin < 0.
- 7-DOF/6-DOF default regression suites unchanged.

## Outputs
results/exp-e2/ (stepN.md, csv/, plots/, parts/), results/<date>-exp-e2-summary.md, EXPERIMENT_LOG entry.
