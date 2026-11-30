# EXP-B: Make two 6-DOF arms work in the two new workspaces (bottle cap, desk) using shared motion information

Owner: Hermes (Opus lead, Haiku workers, delegated-eval-loop skill, lead writes checks). Spec by the coordinator,
2026-11-25, on Jayanth's instruction: "we need 6-DOF to work in the two workspaces; abandon the pick/reorient/place task".

## Goal
Design and verify, in simulation, two bimanual tasks done by two 6-DOF arms on the Kobuki base, where the arms share
motion information (one arm's planned motion is known to the other) to avoid colliding with each other:
- W1 Bottle cap: one arm holds the bottle body, the other unscrews the cap.
- W2 Desk: both arms open a desk drawer together.
The stand-up / pick-reorient-place task is abandoned (EXP-A closed). Reuse its infrastructure: arm_dof:=6 mode
(j2b fixed), IK, collision model, choreography/planner code, harness, Gazebo launch.

## Assumptions (stated, change only if Jayanth says so)
- 6-DOF arm = current 7-DOF arm with shoulder roll j2b fixed. Fixed angle is a DESIGN VARIABLE: test 0, +/-15, +/-30 deg.
- Bottle: 500 ml PET, body dia 65 mm, height 200 mm, cap dia 30 mm, mass 0.55 kg full. Cap modelled as a revolute joint
  with a friction/break-away torque parameter T_cap (sweep 0.2, 0.5, 1.0, 1.5 N m; record required wrist torque).
  Unscrewing = 3 turns of 120 deg with regrasp (wrist roll range limited), or continuous if the wrist allows.
- Desk: drawer pulled straight out 0.20 m, handle(s) at a height the arms can reach from the Kobuki (start with the
  existing table heights: surface 0.10-0.14 m; also try handle at 0.20 m and 0.30 m). Default = wide drawer with two
  handles 0.30 m apart, both hands pull together (closed chain). Drawer = prismatic joint with friction F_pull (sweep 5,
  10, 20 N). [Desk interpretation pending Jayanth's confirmation; if he chooses differently, adapt W2.]
- Objects placed on a surface in front of the robot; robot parks with the object 0.25-0.35 m ahead (reuse approach logic).

## Steps
1. Workspace models: add W1 and W2 to the offline model (geometry + collision capsules for bottle, cap, desk, drawer,
   handles) and as Gazebo worlds (bottle with revolute cap, desk with prismatic drawer). Keep the old sections untouched.
2. Task motions: write the choreography for each task as waypoint legs (approach, grasp, act, release, retreat) for both
   arms. W1: hold arm power-grasps bottle body; turn arm grasps cap and turns with wrist roll, regrasping as needed.
   W2: both hands grasp handles, pull 0.20 m in a straight line, release, retreat.
3. Placement sweep (offline, kinematic): for each task, each fixed-j2b angle, and each planner, sweep object placement on a
   grid in front of the robot (x 0.20-0.40 m step 0.025, y -0.10..+0.10 step 0.025, plus the heights above). Planners:
   P0 independent (each arm alone), P1 leader-follower (leader publishes its link positions over time, follower avoids
   them as a moving obstacle, may retime), P2 joint search over both arms' branch choices with arm-arm clearance in the
   cost. Also run the 7-DOF arm with P0 as a reference.
4. For each run record: success (all waypoints IK-solvable, joint limits respected, max joint step <= 45 deg), min
   clearance by pair type (self, arm-arm, floor, base/mast, object/desk, excluding intended grasp contacts), which links,
   which waypoint; and joint torques along the path (gravity + task load T_cap or F_pull + 0.5 kg payload where relevant).
5. Decision rule (fixed now, before results): 6-DOF is viable for a task if, with P1 or P2, it succeeds at >= 90% of the
   placements in the region where 7-DOF P0 succeeds, with every clearance >= 2 mm (no contact; 2 mm = what 7-DOF achieved
   on the old task). Report the 5 mm margin count too. Report how much sharing adds: success(P1/P2) minus success(P0).
6. Gazebo check (only for the best 6-DOF configuration per task, if it passes the rule): run the task headless with the
   revolute cap / prismatic drawer; pass = cap turned >= 360 deg (W1) / drawer opened >= 0.18 m (W2), no unintended
   contact, bottle/desk not knocked over (tilt <= 8 deg). Record joint torque peaks.
7. Write-up: maps of feasible placement per task x DOF x planner, the torque table per joint (input to motor and
   cycloidal-gear sizing), decision, open issues, commands to reproduce. Append EXPERIMENT_LOG entry.

## Checks (lead writes them before delegating; workers may not edit them)
- No regression in default 7-DOF mode for the existing suites (77/56/26/42 + harness) at the end of step 2 and step 5.
- Each step's own objective check (e.g. CSV with the full grid per config, worlds load headless, choreography IK-solvable
  at nominal placement).

## Outputs
~/work/results/exp-b/ (step<N>.md, csv/, plots/, logs/), ~/work/results/<date>-exp-b-summary.md, EXPERIMENT_LOG entry.
Work on a new branch exp-b-6dof-tasks from exp-a-6dof-shared. Do not push.

## Budget and housekeeping
Effort high (xhigh only for planning/hard debugging). Prefer offline work; ros-box only for Gazebo; always stop it.
Run W1 and W2 in parallel where independent. If blocked, write the question in step<N>.md with STATUS: BLOCKED.
