# EXP-A: Can a 6-DOF arm avoid elbow collisions if it knows the other arm's motion?

Owner: Hermes (Opus lead, Haiku workers, delegated-eval-loop skill). Spec written by the coordinator, 2026-11-24.

## Research question
The project moved from 6 to 7 DOF per arm because, in 6 DOF, the elbow collided during the reorient (stand-up) cycle.
Guide's question (2026-11-24): if one arm's planned motion is shared with the other, can two 6-DOF arms finish the
reorient cycle without the collisions, so the 7th joint is not needed?

Known history (final_project/reorientation/DESIGN_7DOF.md section 13): 6-DOF self-collision -19.6 mm, arm-arm clearance
+5.6 mm at 90 deg; 7-DOF +2.0 mm and +38.7 mm. Note: sharing information can only fix ARM-ARM collisions, not
self-collisions (an arm hitting its own body/base/mast). So first split the failures by type.

## Where to work
- Code is in /home/ubuntu/bimanual_ws on ros-gazebo. Make a working copy on the Hermes box (~/work/bimanual_ws) for
  offline work, and create git branch `exp-a-6dof-shared`. Never modify main/default behaviour: the 6-DOF mode must be
  behind a flag/parameter, and the 7-DOF default must stay byte-for-byte equivalent in behaviour.
- Offline work (IK, collision model, harness.py, pytest) runs on the Hermes box with python3.12 if possible (cheaper).
  Use ros-gazebo (via sim-lock + ros-box) only for Gazebo runs and anything needing ROS.
- Shared modules (ik.py, collision.py, choreography.py, flip_task.py ...) are byte-identical across the four workspaces
  and guarded by SHARED_FILES.sha256. Make changes in one place and keep all copies + manifests consistent.

## Steps
1. 6-DOF variant: lock the shoulder-roll joint j2b at the value the old 6-DOF design used (see DESIGN.md / git history;
   if unclear, 0 rad and say so) in IK, collision model and xacro, behind a parameter (e.g. arm_dof: 6|7).
2. Baseline: run the 40 flip configurations used in DESIGN_7DOF.md with independent per-arm planning in 6-DOF mode and in
   7-DOF mode. For every config log: solved yes/no, min clearance by pair type (self, arm-arm, floor, base/mast, object),
   which links, and at which waypoint. 7-DOF numbers should reproduce ~+2.0 mm self and ~+38.7 mm arm-arm; if not, stop
   and report the discrepancy before continuing.
3. Planner P1 leader-follower: left arm plans first and publishes its link positions over time (swept volume per
   waypoint). Right arm treats them as a moving obstacle when choosing its IK branch / swivel-free solution and timing
   (it may delay or reorder its legs).
4. Planner P2 joint planning: search both arms' branch choices together, reusing the existing dynamic-programming
   search over branches, with arm-arm clearance in the cost.
5. Metrics per planner (independent, P1, P2) in 6-DOF, plus the 7-DOF baseline: configs solved / 40, min arm-arm
   clearance (mm), min self clearance (mm), cycle waypoints and duration, largest joint step (deg, cap 45).
6. Decision rule (state it in the report): 6-DOF + sharing is viable if it solves >= 38/40 with >= 5 mm clearance on
   every pair. Otherwise keep 7-DOF and explain which collision type blocks it.
7. Only for the best 6-DOF planner, if it passes the rule: run the reorient section in Gazebo (headless) and record the
   verify_node PASS/FAIL lines for both objects.

## Checks (objective, exit 0/1)
- No regression: existing offline suites still pass in default 7-DOF mode (pick-place 77, reorient 56, perceive 26,
  navigate 42) and harness.py passes; SHARED_FILES.sha256 hashes consistent across workspaces.
- Experiment script produces results CSV with 40 rows per planner/mode and the summary table; 7-DOF baseline within
  +/-1 mm of the documented numbers (or the discrepancy is reported and the run stopped).
- Workers never edit tests, check scripts, or these criteria.

## Outputs
- ~/work/results/<date>-exp-a-*.md: summary, method, table, decision, open issues, exact commands to reproduce.
- ~/work/results/exp-a/: per-config CSV, plots (clearance per config per planner), logs.
- Append a dated entry to ~/work/EXPERIMENT_LOG.md (what ran, result numbers, file paths). The coordinator syncs this
  into the project's master experiment log.
- Keep the branch committed locally with clear messages; do not push anywhere.

## Budget and housekeeping
- Use --reasoning xhigh only for the initial plan and for hard debugging; high otherwise.
- Always ros-box stop after Gazebo runs. Prefer offline runs.
- If blocked (missing data, ambiguous 6-DOF definition), write the question in the results file and stop that branch
  of work rather than guessing silently.
