# EXP-G2: Drawer task with a 13 cm pull (W2)

Owner: Hermes on Jayanth's PC / RC session, btp profile. Spec by the coordinator, 2026-11-28 21:45 IST.
From Jayanth (typed, 2026-11-28 16:13 UTC): "can we make the drawer pull limited to 13 cm?"
Branch exp-g2-drawer-13cm from exp-g-grasp-planner. Do not push. Do NOT touch D:\prime-agent-harness.

## Why (EXP-G finding)
A full 0.20 m pull from the robot's standing position drives the left hand 37 mm into the robot's own base. EXP-G also
found the Gazebo W2 plan had the desk 10 cm closer and 10 cm to the side of where it is, and the old grip never
touched the handle bar.

## Change (only these; everything else frozen)
- Drawer pull target 0.13 m. Pass rule: drawer travel >= 117 mm (same 90% rule as 180 of 200 mm). Drawer friction
  stays 10 N. Label every write-up: "pull shortened from 0.20 m to 0.13 m because a full pull hits the base".
- Plan uses the real Gazebo desk and handle positions.
- Opt-in grasp mode (like EXP-G grasp_mode.py): pads wrapped or hooked behind each handle bar, pre-grasp 50 mm back,
  straight approach, effort-limited close, pull, open, retreat.
- Both arms on ONE shared timeline (closed chain: same start/stop per segment, no independent per-arm resampling).
- Grip efforts, hand roles, robot model, base placement unchanged.

## Steps
1. Plan + surface-distance check (expc.pose_report signed distance) at every waypoint and interpolated step:
   no penetration > 1 mm except pad-to-handle while closed; no arm-arm, arm-base, arm-desk contact. Per-waypoint table.
   If 0.13 m still hits the base, report the largest clean pull length.
2. Gazebo: run_w2.sh --grasp (one command), --record, fixed camera, 12-frame contact sheet, honest caption with
   drawer travel, PASS/FAIL. World-frame tilt and contact checks as in EXP-S; check_gazebo_honesty.sh passes.
3. Write-up results/exp-g2/summary.md + EXPERIMENT_LOG timeline entry. RC reviews the contact sheet before relay.

## Budget
About 3 h. If a step stalls > 1 h, STATUS: BLOCKED with the reason.
