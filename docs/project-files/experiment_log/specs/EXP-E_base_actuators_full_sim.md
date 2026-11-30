# EXP-E: Base-mounted (parallel) actuators vs motors at the joints, full simulation

Owner: Hermes on Jayanth's PC, same architecture. Spec by the coordinator, 2026-11-25, from Jayanth's answer 8:
"Base-mounted actuators: you can do a full simulation." Payload stays 500 g. Start after EXP-D step 2 (needs motor
masses). Branch exp-e-base-actuators from exp-b-6dof-tasks. Do not push. Do not touch D:\prime-agent-harness.

## Question
If the heavy motors (shoulder, elbow, maybe wrist pitch) sit at the base/shoulder and drive the joints through a
transmission, does the arm get lighter and need less torque, and is it still accurate and stiff enough for W1 and W2?

## Variants (6-DOF, j2b locked at the angle EXP-C picks; use 0 deg until then)
- V0: motors at every joint (EXP-D assignment).
- V1: elbow motor moved to the shoulder, driven by belt/cable (timing belt GT2 class, assumed efficiency 0.9).
- V2: elbow and wrist pitch motors at the shoulder (cable/belt), parallel-link option for the elbow
  (4-bar parallelogram, like many desktop arms).
- V3: shoulder and elbow motors in the base/mast, parallelogram linkage (SCARA-like/Dobot-like layout).
Industry-standard transmission values with sources (belt stiffness, cable stretch, efficiency, backlash).

## Steps
1. Build URDF/xacro variants with motor masses relocated and transmission modelled (gear/belt ratio, stiffness as a
   spring, efficiency, backlash). Keep link geometry identical where possible; state any change.
2. Simulate W1 and W2 at the nominal placement plus 5 grid placements per task, in MuJoCo (fast) and confirm the best
   variant in Gazebo. Record per joint: peak/RMS torque, motor-side torque, energy per task, end-effector error under
   500 g payload (from transmission compliance and backlash), tip-over margin of the Kobuki, total mass.
3. Compare variants in one table and choose by a rule fixed now: pick the lightest variant whose end-effector error
   is <= 5 mm and all motors have >= 1.5 safety factor in both tasks; tie-break on energy.
4. Write-up: table, plots (torque per joint per variant, error), recommendation, what it changes in EXP-D. Append
   EXPERIMENT_LOG entry.

## Checks
- Each variant's URDF loads in both MuJoCo and Gazebo; mass totals match the BOM sum within 1%.
- Transmission model sanity test: static load gives the hand-calculated deflection within 10%.

## Outputs
results/exp-e/ (variants/, csv/, plots/, step<N>.md), results/<date>-exp-e-summary.md.
