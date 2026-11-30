# EXP-H: Two-arm coordination (take turns, leader-follower, joint planning)

Owner: RC session + Hermes on Jayanth's PC, btp profile. Spec by the coordinator, 2026-11-28 21:50 IST.
From Jayanth (typed, 2026-11-28 16:17 UTC): "Let's add all three ways to coordinate the arms and make sure this is well
documented." Branch exp-h-coordination from exp-g-grasp-planner (merge exp-g2 drawer changes when EXP-G2 finishes).
Do not push. Do NOT touch D:\prime-agent-harness. Gazebo runs wait for the sim lock: EXP-G2 goes first.

## Why (EXP-G finding)
With correct grasps (0.5 mm contact), the W1 cap run still knocks the bottle over during transfer moves. The P0
planner plans each arm alone and resamples both onto a common step count, which destroys the intended order
(left grips first, then the right hand comes to the cap). Plan check: 2-9 mm arm-arm / arm-bottle overlaps, only
during transfers.

## The three modes (all opt-in, e.g. EXPH_COORD=seq|lf|joint or run_w1.sh --coord <mode>; default P0 unchanged)
1. seq (take turns): one shared timeline; segments run strictly in order; while one arm moves the other holds its
   joint positions. No per-arm resampling. Order for W1: both approach in turn -> left grasps bottle -> right comes
   to the cap -> 3 x (turn 120 deg, open, rotate back, regrasp) -> release right -> release left -> retreat.
2. lf (leader-follower): the leader arm (left, holding) plans first; its swept link volumes over time are a moving
   obstacle for the follower (right), which plans around them and may retime (wait). Reuse EXP-B's P1 code where it
   fits; state what was reused and what was changed.
3. joint (plan both together): one 14-joint search (e.g. RRT-Connect or the EXP-B P2 joint search) with arm-arm,
   arm-object, arm-base and object-desk clearance in the collision check; then time-parameterise as one trajectory.

## Fixed (everything else frozen)
Robot model, hand roles (right 1.5 N turns the cap, left 6 N holds), grip efforts, scene, base placement, EXP-G grasp
poses, honesty rules (no applied forces, no welds, no synthetic data, check_gazebo_honesty.sh).

## Steps
1. Implement the three modes for W1. W2 (EXP-G2 drawer, 13 cm) already uses a shared timeline = seq; also run
   lf and joint on W2 if time allows.
2. Plan check per mode (expc.pose_report signed surface distance, every waypoint + interpolated step <= 2 deg):
   no penetration > 1 mm except pad contact while closed; no arm-arm contact. Per-waypoint tables.
3. Gazebo per mode: run_w1.sh --grasp --coord <mode> --record, fixed camera, 12-frame contact sheet, honest caption.
   Measure: bottle tilt (world frame), unintended contacts, cap hand on cap (contact log), cap angle, drawer travel.
   Expected by calculation: the cap slips (1.5 N right hand ~0.045 N m < 0.2 N m). The coordination pass rule for this
   experiment is: bottle upright (tilt <= 8 deg), no arm-arm or unintended arm-bottle contact, cap hand closes on the
   cap. Task pass (cap >= 360 deg) reported separately, honestly.
4. Comparison table per mode: plan-check result (min clearance, worst pair), planning time (s), task duration (s),
   number of segments, Gazebo outcome (tilt, contacts, cap angle), video path, code complexity (lines, what changed).

## Documentation (Jayanth asked for this explicitly)
- results/exp-h/COORDINATION.md: plain-language explanation of each mode (what it does, a small diagram or step
  list, pros/cons, when to use it), how to run each one (one command), and the comparison table with links to
  videos and logs. Written for someone new to robotics.
- Code: docstrings on every new function, a README section in exps/gazebo/ listing the modes and flags.
- EXPERIMENT_LOG timeline entries for every step, including rejections.
- RC reviews each contact sheet frame by frame before anything goes to Jayanth.

## Budget
About 6-8 h total (seq ~2-3 h, lf ~2 h, joint ~2-3 h). If a mode stalls > 1.5 h, STATUS: BLOCKED with the reason,
then move on to the next mode.

## Outputs
results/exp-h/: COORDINATION.md, step<N>.md, plan-check tables, Gazebo logs, videos, contact sheets, summary.md.
