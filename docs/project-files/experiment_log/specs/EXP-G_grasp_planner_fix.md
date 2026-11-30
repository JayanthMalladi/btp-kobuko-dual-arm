# EXP-G: Grasp planner fix (physically executable cap and drawer plans)

Owner: Hermes on Jayanth's PC, btp profile (Opus lead high, max 2 Haiku workers, lead-written checks, guard on).
Spec by the coordinator, 2026-11-28 10:50 IST. From Jayanth (typed, 2026-11-28 05:16 UTC): "fix the grasp planner".
Branch exp-g-grasp-planner from exp-s-task-sim. Do not push. Do NOT touch D:\prime-agent-harness.

## Why (EXP-S finding, 2026-11-28, results/exp-s/gazebo/W1_plan_diagnosis.md)
The EXP-B planner treats a grasp as the hand OVERLAPPING the object and whitelists that overlap as intended contact.
- W1 cap: left palm/fingers 3-25 mm inside the bottle at waypoints 8-18; the cap hand never reaches the cap (only the
  bottle body, -15 mm at wp22); arm-arm finger overlap up to 5.5 mm, palm-finger 9.6 mm.
- W2 drawer: the "pull" is the palms pressed 5 mm into the drawer face (no handle grip); fingers 5 mm into the desk;
  left fingers 40-47 mm into the robot's own base at wp21-27; palms overlap ~11 mm when unparking and parking.
In Gazebo the arm tracks every waypoint (0.04-0.08 rad) but pushes the bottle over (cap 0 deg) and the drawer moves
0.2 mm. The plans are not physically executable.

## Scope (frozen everywhere else)
Change ONLY the grasp and approach planning for W1 and W2. Keep the robot model, hand assignment (right hand turns
the cap, 1.5 N; left holds the bottle, 6 N), gripper efforts, scene, base placement (bottle at x = 0.30 m as in Gazebo),
task pass rules and the EXP-S honesty rules. A hand swap or a grip-force change is NOT part of this spec; it needs
Jayanth to type it.

## Steps
1. Grasp model. For each grasp define a grasp frame on the object's real surface and a pre-grasp pose:
   - Bottle body (left hand): power grasp around the 65 mm body; fingers open to >= body diameter + 10 mm on approach.
   - Cap (right hand): pinch/wrap on the 30 mm cap, fingers open >= cap diameter + 6 mm on approach; regrasp sequence
     (turn 120 deg, open, rotate back, regrasp) x 3.
   - Drawer handles (both hands): wrap or hook around each handle bar using the scene's handle geometry, so pulling
     pulls on the bar (not friction on the drawer face).
   Sequence per grasp: pre-grasp 50 mm back along the approach axis -> straight-line approach -> close with the
   gripper effort limit (position target past contact, effort-limited) -> act -> open -> retreat.
2. Collision rule (replaces the whitelist). Every waypoint and interpolated step (<= 2 deg joint steps): no penetration
   > 1 mm between any robot link and bottle/cap/desk/drawer/base/mast/other arm/floor. The ONLY allowed contact is
   finger PAD to the grasped object, 0-1 mm, during the closed phase. No arm-arm overlap at any step.
3. Plan for the 7-DOF reference at the nominal W1 and W2 placements. Write per-waypoint tables (min distance per pair
   type, which links), as in W1_plan_diagnosis.md. If a grasp is unreachable without collision, say so plainly, with
   the blocking pair (that is a finding, not something to hide).
4. Gazebo runs with the new plans: run_w1.sh / run_w2.sh (one command each), headless + --record, fixed camera,
   12-frame contact sheet, honest captions. Pass rules (EXP-S step 2): cap >= 360 deg, drawer >= 180 mm, bottle tilt
   <= 8 deg (world-frame tilt check), no unintended contacts (no grasp whitelist outside pad contact while closed).
   Expected by calculation: the cap may still slip (1.5 N right hand ~0.045-0.07 N m < 0.2 N m). If so, the video must
   show the hand ON the cap and slipping, the bottle upright. Report cap angle, slip, tilt, drawer travel, grip state.
5. Optional, only if steps 1-4 are done within the budget: run the same grasps through the EXP-C mesh checker at the
   7-DOF reference placements and report how the reference region changes (the 6-DOF 81%/41% verdict was measured
   against that region).

## Checks (lead writes first; workers may not edit them)
- Plan check script: fails if any penetration > 1 mm outside pad contact, any arm-arm overlap, or joint step > 2 deg.
- check_gazebo_honesty.sh passes (no synthetic/fallback paths, no '|| true' around spawn/controller/replay, no
  sim-lock removal, real run_wX_gazebo.log + gazebo_task_wX.json + joint_state_wX.csv present).
- No applied force/torque on cap, drawer or base; no weld/attach between hand and object.
- 7-DOF/6-DOF default regression suites unchanged.
- RC coordinator session reviews each contact sheet frame by frame before anything goes to Jayanth.

## Budget
About half a day. If a step stalls for > 1 h, write STATUS: BLOCKED with the reason in step<N>.md and stop that step.

## Outputs
results/exp-g/: step<N>.md, plan_check tables, Gazebo logs, videos, contact sheets, summary.md, EXPERIMENT_LOG entry.
