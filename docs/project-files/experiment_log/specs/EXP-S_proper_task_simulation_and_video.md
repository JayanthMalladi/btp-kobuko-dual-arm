# EXP-S: Proper task simulation + video evidence for every result

Owner: Hermes on Jayanth's PC, btp profile (Opus lead high, Haiku workers, lead-written checks, guard on).
Spec by the coordinator, 2026-11-27 02:55 IST, from Jayanth (typed, 21:21 UTC):
"the arms are just twitching in arbitrary space ... How do I believe that the workspace was actually accomplished ...
Make sure the simulations are proper. ADD NEW RULE: every result of an experiment should be backed by a clean working
video of a simulation where I can clearly see the results of your experiment."
Branch exp-s-task-sim. Do not push. Do NOT touch D:\prime-agent-harness. Supersedes EXP-V steps 4-5.

## Standing rule (applies to EXP-C, E, E2, F and every future experiment)
A result is not "done" until a real-physics simulation video shows it happening: the task is executed, the object
visibly moves (cap turns, drawer slides), the collision or tip is visible. No pose playback counts as evidence.
Results that are only geometric/analytic must be labelled that way in every write-up until a video backs them.

## Step 0: Audit the existing clips (read-only, honest)
Extract ~12 frames per clip (clips 2-6) into a contact sheet, look at them, and write what each clip ACTUALLY shows,
frame by frame, vs what its caption claims. Diagnose the "twitching in arbitrary space": joint name/order mapping,
deg vs rad, wrong trajectory file, missing interpolation, base not placed at the task, etc. Mark clips 3-6
"pose playback, not evidence". Keep clip 2 only if it passes the step 5 video checks.

## Step 1: Task scene in MuJoCo (main physics sim)
Same robot models the numbers came from (URDF -> MJCF; 7-DOF reference, 6-DOF V0), Kobuki base on wheels with a free
joint (not fixed to the world), desk with the two-handle drawer (slide joint, 10 N friction, 0.20 m travel),
bottle with a cap on a hinge (0.2 N m break-away, thread pitch per EXP-B). Grasp by real contact and friction
(pads, condim >= 4, tuned solref/solimp); NO weld, attach or kinematic constraint between hand and object.
Timestep and solver settings written down. Gazebo is optional; if used, fix the cap SDF friction tag placement.

## Step 2: Validation gate: the 7-DOF reference must actually do both tasks
Closed-loop controller (joint position/impedance + task-space trajectory from the planner), the base placed at the
nominal W1 and W2 placements. Pass: cap turned >= 360 deg (regrasps allowed) and drawer pulled >= 180 mm, base
tilt <= 8 deg, no unintended contacts. Video of each. If it fails, fix the grasp/controller/scene and document what
was changed; do NOT go on until it passes. Any results that depended on a non-validated sim are flagged.

## Step 3: 6-DOF executes the same tasks
At (a) the nominal placement, (b) 3 placements the mesh checker calls feasible and (c) 3 it calls infeasible, per task.
Video each run. Report agreement between the checker verdict and the executed result. Where 6-DOF fails, the video
must show why (arm hits mast/base, joint limit, slip, tip).

## Step 4: Option B and tipping under physics
V0 with the 500 g payload, base free on wheels: (a) without the reach limit doing the worst task pose -> show it tip;
(b) with the 225 mm limit doing the feasible W2 end-of-pull -> show it stay upright while working. Log the base tilt.

## Step 5: Video checks (lead writes these first; every clip must pass)
- Scripted: no frame-to-frame joint jump > 2 deg and joint speeds within the EXP-D motor limits (no twitch);
  the EE tracks the planned path within 5 mm; object state (cap angle, drawer travel, base tilt) logged and equal to the
  caption numbers; the model contains no weld/attach constraint between hand and object.
- Visual: the lead builds a 12-frame contact sheet per clip and writes a plain description of what happens. The RC
  coordinator session views the same contact sheets and must agree before anything goes to Jayanth.
- Framing: fixed camera that shows the robot, the base footprint and the object; 1280x720 30 fps, real-time
  (state the real-time factor); slow-motion inset at contact moments; caption with experiment, pass rule,
  measured number, PASS/FAIL.

## Step 6: Re-label and re-report
Update EXP-C, E, E2 summaries: each result is marked VIDEO-BACKED (with clip path) or ANALYTIC ONLY.
results/exp-s/: videos, contact sheets, INDEX.md, step summaries, EXPERIMENT_LOG entry.

## Scheduling
EXP-S takes priority on workers and the sim. EXP-F continues at max 2 workers; its results must get step-4-style
videos before they count. Pause EXP-V steps 4-5 (superseded).
