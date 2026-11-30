# EXP-F: Is the Kobuki the right base? Stability and load study

Owner: Hermes on Jayanth's PC, btp profile, same architecture. Spec by the coordinator, 2026-11-26, from Jayanth's
"do all three" (option C). Branch exp-f-base-study from exp-e-base-actuators. Do not push. Do not touch the main repo.
Runs after EXP-C (or in parallel at max 2 workers if the Gazebo lock is free); offline-first.

## Why
The robot (two 6-DOF arms, EXP-D motors, electronics) adds roughly 9.5-10 kg on top of the Kobuki chassis against a
5 kg load rating (verify: exclude the Kobuki's own chassis/wheels from "load"), and its footprint (rhombus +-150 x
+-115 mm in the model) is too small: every arm layout tips in some 500 g task poses (EXP-E step 6).

## Constraints
No spending: prefer fixes from lab material. Industry-standard values where unknown, with sources.
Keep the two tasks (W1 bottle cap, W2 desk drawer, 500 g payload) and EXP-E's 152 task poses as the test set.

## Steps
1. Load audit: what counts against the Kobuki 5 kg rating (from the Kobuki/TurtleBot2 docs), current total added
   load per layout (V0, V2), and what wheel/motor/battery effects exceeding it has (speed, current, gearbox life).
   State clearly how far over we are, with the arithmetic.
2. Mass reduction potential: per item (motors, gears, drivers, structure, electronics), what could realistically be
   cut (lighter motors on low-torque joints, smaller drivers, hollow/printed links). Give the best achievable total.
3. Stability options on the Kobuki, each simulated on the 152 poses (support polygon + CoG, and MuJoCo for 3 worst):
   (a) deployable outriggers / stabiliser feet lowered during manipulation (sizes for margin >= +20 mm);
   (b) wider deck plate with extra passive casters;
   (c) ballast: move batteries/electronics low and rearward;
   (d) arm mounting position change (shoulders further back / lower on the mast).
   Report margin, added mass, parts, and whether it interferes with driving or with the EXP-C collision results.
4. Alternative base class: required specs for a base that carries the robot without these fixes (payload >= the
   step-1 load with margin, footprint for margin >= +20 mm). List generic options by class (industry standard), and
   note if anything suitable may already be in the lab (Jayanth to confirm). No purchasing.
5. Recommendation: one ranked list of fixes (cheapest effective first), combined with EXP-E2 A/B, plus open questions
   for Jayanth.

## Checks (lead writes first)
- Every load figure traces to a source or the mass inventory (audit/mass_inventory.json).
- Support-polygon calc agrees with the EXP-E audit hand calc on the same 3 poses within 2 mm.
- Each option's margin table covers all 152 poses.

## Outputs
results/exp-f/ (stepN.md, csv/, plots/), results/<date>-exp-f-summary.md, EXPERIMENT_LOG entry.
