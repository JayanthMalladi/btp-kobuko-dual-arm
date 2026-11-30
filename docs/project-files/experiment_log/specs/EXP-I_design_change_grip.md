# EXP-I: Design-change grip tests (hand swap for the cap, handle friction for the drawer)

Owner: RC session on Jayanth's PC, btp profile. Spec by the coordinator, 2026-11-29 03:20 IST.
From Jayanth (typed, 2026-11-28 21:47 UTC): "run both". This answers the two offered tests: "run the hand swap test"
(cap) and "set handle friction" (drawer). Branch exp-i-design-change from exp-h-coordination (f0e702c). Do not push.
Do NOT touch D:\prime-agent-harness. LABEL EVERY OUTPUT: "DESIGN CHANGE vs frozen baseline". Earlier results stay as they are.

## Why (EXP-G2 / EXP-H finding)
The motion is solved: hands land on the cap and on the handle bars with no collisions. Both tasks fail on grip force.
- Cap: right hand 1.5 N/finger -> ~0.045 N m vs 0.2 N m needed; cap turns 17-45 deg then slips.
- Drawer: bars have no friction value (Gazebo default mu 1), usually one pad per hand loaded, 3-7.6 N delivered vs 10 N.

## I-1 Cap: hand swap (W1)
- The LEFT hand (6 N/finger, ~0.27 N m by calc) turns the cap; the RIGHT hand (1.5 N) holds the bottle body.
- Use the EXP-H take-turns (seq) mode with the fingertip fix, mirrored for the swapped roles. Same grasp rules (EXP-G),
  same plan check (no penetration > 1 mm except pad contact while closed, no arm-arm contact).
- Report first, by calc: can the 1.5 N right hand hold the bottle against 0.2 N m of reaction torque without the
  bottle spinning or tipping? (If not, it is a finding; still run it and show it.)
- Gazebo: --record, 12-frame contact sheet, honest caption. Measure: cap angle (pass >= 360 deg), bottle tilt
  (<= 8 deg), bottle spin about its axis, contacts, slip.

## I-2 Drawer: handle friction (W2, 13 cm pull, pass >= 117 mm)
- Give the handle bars a realistic rubber-pad-on-metal friction (state the value and source, e.g. mu 0.8-1.0 for
  metal, or match the pads' 2.2 if justified; say which and why). Fix the grasp so BOTH pads of each hand press on
  the bar (check from the contact log). Finger efforts unchanged.
- Report the pull force delivered (contact log) vs 10 N, and the drawer travel. Gazebo --record, contact sheet, caption.
- Optional variant I-2b, only if I-2 fails and time allows: handle bars with a 20-25 mm gap behind them so the fingers
  hook and pull on the bar shape (scene geometry change, labelled separately).

## Fixed
Robot model (except hand roles in I-1), finger efforts, cap resistance 0.2 N m, drawer friction 10 N, base placement,
honesty rules (no applied forces, no welds, no synthetic data, check_gazebo_honesty.sh passes).

## Outputs
results/exp-i/: step notes, plan-check tables, Gazebo logs, videos (gazebo_videos/expi_*.mp4) + sheets, summary.md;
add the new videos to gazebo_videos/INDEX.html and the "BTP Gazebo videos" artifact in a "Design changes" section.
EXPERIMENT_LOG entries. RC reviews each contact sheet frame by frame before relay.

## Budget
About 3-4 h total. If a step stalls > 1 h, STATUS: BLOCKED with the reason and move to the other test.
