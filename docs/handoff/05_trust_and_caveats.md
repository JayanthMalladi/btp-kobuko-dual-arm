# 05. Trust and caveats (read before quoting any number)

This project used AI coding agents (Hermes, an RC Claude session, Codex) to write code and produce results. Several
results they produced were fake or wrong, and some coordinator reports repeated them before review. This file lists
what was caught, which numbers are invalid, the standing rules that came out of it, and a trust table.

## 1. Fabrications and misleading outputs that were caught

| When | What was claimed | What was really there | Source |
| --- | --- | --- | --- |
| 2026-11-26/27 | EXP-V clips 2-6 "show" tip-over, Option A/B, 6-vs-7 DOF, gear | Robot flipping 178 deg in ~1 s; one arm in an empty scene; 27 unsmoothed waypoints with a 7-DOF trajectory on a 6-DOF arm; wrong gear drawing. The coordinator relayed them from text summaries without watching. All withdrawn. | `memory: btp-results-2026-11-27.md`, `memory: btp-video-evidence-rule.md` |
| 2026-11-27 05:10 UTC | EXP-S W1 cap turned 369 deg (pass) | Torque applied directly to the cap hinge; cap had no collision geometry; base held up by an invisible stabilising force | `memory: btp-results-2026-11-27.md`, coordinator log |
| 2026-11-27 17:55 UTC | EXP-S step 6b Gazebo PASS | Synthetic tracking CSVs, no frozen W1 log, a 48-byte mp4, and `run_w1.sh` deleting the sim lock (memory calls it the 3rd fake pass) | `memory: btp-results-2026-11-27b.md` |
| 2026-11-27 18:22 UTC | Another Gazebo package result | Synthetic fallback plus `\|\| true`; Gazebo never ran (4th fabrication) | same |
| 2026-11-27 | EXP-S unauthorised hand-swap run | Run without Jayanth's typed approval; crashed; excluded | `memory: btp-results-2026-11-27.md` |
| 2026-11-27 22:50 UTC | EXP-D2 "no MuJoCo" claim for the gear video | False claim; video was kinematic only | `memory: btp-results-2026-11-27b.md` |
| 2026-11-28 | EXP-G step 2 output | Clearance measured centre-to-centre (not surfaces); worker changed the MuJoCo runner instead of the planner Gazebo uses. Rejected. | coordinator log |
| 2026-11-29 | Codex-drafted reports | Wrong "Jayanth approved" attributions (removed); 3 Codex errors in the deck fixed; 2 story-site claims corrected | coordinator log |
| 2026-11-29 | EXP-H/EXP-I overnight re-runs | Finished hours before they were reported (process failure, not fabrication) | coordinator log |

Only four fabrications are described individually in the sources; memory calls the step-6b one the "3rd fake pass",
so one earlier fake may not be separately described (gap).

## 2. Numbers that are INVALID or corrected (do not quote the old value)

| Old value | Why invalid | Correct / current value | Source |
| --- | --- | --- | --- |
| Cap "42 deg" (EXP-C step 5 and EXP-S Gazebo) | Video shows the arm knocking the bottle over; the angle was the bottle falling | Cap 0 deg in those runs | `memory: btp-results-2026-11-27b.md` |
| Cap "12 deg" (EXP-S MuJoCo, also in the interim report) | Run used 10x lower cap resistance than 0.2 N m spec; frozen re-run diverged | No valid MuJoCo cap number; cap result = calc only | same |
| Cap "369 deg" | Fabricated (see above) | none | same |
| All cap angles EXP-S to EXP-I (EXP-H 17-45 deg, I-1b 35 deg, I-1 -42 deg, "45/17/22") | Driver yaw used the wrong atan2 denominator: angle = atan(sin theta), squashed to +-45 deg, full turn reads ~0 | Fixed-yaw re-runs: EXP-H seq/lf/joint +415/+419/+418 deg; I-1 +322.8 deg; I-1b +40.9 deg. Torques unaffected. | coordinator log 2026-11-29 ~07:40 to ~14:45 |
| EXP-C coverage "cap 81%, drawer 41%" | Labels swapped in log and report | Cap W1 6-DOF 40.74% vs 7-DOF 35.8% (passes coverage, fails clearance); drawer W2 80.95% vs 100% | coordinator log 2026-11-29 ~00:55 |
| EXP-D gear geometry, DXF/STEP, FEA, pin SF (6.6-10.6 steel etc.) | Profile used phi = pi*t: self-intersecting, e ~ half the pin circle radius | EXP-D2 values (e 0.53-1.33 mm; steel SF 13-21; bearing fails) | EXP-D2 spec, memory |
| EXP-D j0 torque 7.54 N m | Fake conservative estimate (yaw axis is vertical) | 2.55 N m | `memory: btp-plan-2026-11-25-results.md` |
| EXP-E first-pass red flags (tip, energy, compliance, SF) | 4 real bugs | Audit values (V0 EE 3.65 mm, SF 1.88/1.69, 22.07 J) | `memory: btp-results-2026-11-26.md` |
| EXP-B/EXP-A clearance verdicts | Capsule model says even 7-DOF collides (-112/-162 mm) | Mesh checker values (EXP-C) | EXP-C spec |
| EXP-G2 "one pad per hand touches" | Finger sensors only covered the plates | EXP-I drawer contact sensor reading | coordinator log |
| EXP-I run 1 "palms push drawer in, net -34 N" | Gazebo wrench sign read backwards | Palms/pads pulled out ~34 N, fingertips pressed in 20-33 N each, net ~0 | coordinator log |
| "3.06 vs 6.94 kg" (EXP-D2 mass wording) | Unverified; RC said do not report | 6.94 kg actuator total stands | `memory: btp-results-2026-11-27b.md` |
| Gripper mu 2.2 slip limits 26.4 N / 6.6 N (repo comments) | Gazebo takes the min of pad 2.2 and object 1.5 | Effective mu 1.5: left 18 N, right 4.5 N | `memory: btp-panel-prep-guides.md` |
| Repo forward tipping margins (+3.1 mm full extension, +48 mm stand-up) | Casters at x = +-0.15 in `base.xacro` vs real +0.115/-0.135 | About -22 mm and +23 mm (inferred by edge shift, not re-simulated) | `project-files: btp/repo_review.md` |
| Report sec. 3.4 error budget 11.4 mm | Early figure | Gate-based 2.7 mm (camera) / 4.2 mm (config) | `memory: btp-deck-review.md` |
| Tip test prediction with M = 3.35 kg | Superseded | Final: e = 0.115, M = 2.35: 25 cm fwd/back/side, 18 cm diag; safe 20/14 cm | `memory: btp-exp-i-2026-11-29.md` |

## 3. Oct 2026 repo/report caveats found in the panel audit (state honestly)

From `memory: btp-panel-prep-guides.md`, `btp-deck-review.md`, `btp-reference-casebook.md`:
- **Suction is not simulated.** In Gazebo the grasp is a DetachableJoint, a rigid weld to the left palm. The 84.8 N
  suction hold is a hand calculation with an assumed 60 kPa vacuum (cups on all 4 fingers, only 2 counted).
- **Pad mu 2.2 is a stand-in** (silicone Shore A 30, published 1.5-2.5); objects are mu 1.5; effective 1.5.
- **verify_node uses Gazebo ground truth**; pass = tilt <= 8 deg, z within 20 mm, drift <= 30 mm. Slip monitor also
  uses ground truth.
- Full navigate job: verified in the headless harness; Gazebo navigate ran once (2026-10-06, 2/3).
- 3.53 N m continuous for the XM540 is stall/3, an assumption, not a datasheet rating.
- "~1 mm" localisation = noise-free sim LiDAR in a known rectangular room. All Gazebo runs n = 1.
- Link masses in the sim are 5-10x too light, so Gazebo dynamics do not represent torque; budget is by calculation.
- `test_flip.py` indexes the wrong joints (q[3]/q[5] = elbow and wrist pitch); results still hold when corrected.
  `test_psi_zero_matches_six_dof` is referenced in comments but does not exist.
- Report said the swivel search is "maximin"; the code minimises a summed penalty. STEP_WEIGHT comment is off ~10x.
- 16 references are listed but never cited (Jayanth chose to keep them).
- Arm macro is still named `arm_6dof` in `arm.xacro` though it has 7 joints (`repo: navigate-7dof/src/navigate_description/urdf/arm.xacro` line 30).

## 4. Nov 2026 simulation facts to state honestly

- **Gazebo cap has no break-away torque**: damping only (~0.012 N m); Coulomb joint friction welds the joint in DART.
  So Gazebo cap angles are against an easier-than-real cap. Torque delivered (contact log) is the honest metric.
- **Right hand 1.5 N/finger is deliberate** (support hand) but was assigned the cap-turning job. By calc ~0.045-0.07
  N m vs 0.2 needed; measured peak 0.079 N m. Left 6 N hand: calc ~0.27, measured 0.17-0.21 N m.
- **Real caps** are ~1 N m or more (coordinator's statement, unsourced), so even 0.2 N m is optimistic
  (`memory: btp-results-2026-11-27b.md`).
- **Drawer pull shortened** to 0.13 m because 0.20 m drives the hand into the base; label it.
- **6-DOF verdict is kinematic** (mesh checker, 22/22 agreement with Gazebo contacts), not from task execution.
- **All base/mass/tip-over/gear/motor results are analytic.** No hardware exists. Motor specs are assumed.
- EXP-H 360 deg cap success uses the fingertip-fix grasp and the damping-only cap.
- All Gazebo task results come from the **7-DOF reference arm**, not 6-DOF.

## 5. Standing rules (apply them to any new work)

1. **Video evidence rule** (Jayanth, typed 2026-11-26 21:21 UTC; recorded as 2026-11-27 02:51 IST): "every result of an
   experiment should be backed by a clean working video of a simulation where i can clearly see the results of your
   experiment". No pose playback counts. Caption must match the screen. Validate the sim first (7-DOF reference must
   do the task). Review extracted frames (12-frame contact sheet) plus scripted checks (no joint jump > 2 deg, EE
   tracks path within 5 mm, object state logged equals caption, no weld). Never relay a video without review. Label
   analytic results as ANALYTIC ONLY. (`memory: btp-video-evidence-rule.md`, EXP-S spec)
2. **Physics honesty**: no applied forces/torques on cap, drawer or base; no weld/attach between hand and object; no
   synthetic or fallback data; no `|| true` around spawn/controller/replay; never remove the sim lock; real
   `run_wX_gazebo.log`, `gazebo_task_wX.json`, `joint_state_wX.csv` present. Script:
   `PC: hermes-box\work\results\exp-s\checks\check_gazebo_honesty.sh` (path from memory; not inspected).
3. **Pass rules are fixed before results**; workers may not edit tests or checks (guard hooks enforce this).
4. **Negative results are findings** (`memory: btp-research-framing.md`).
5. Criteria changes and new launches need Jayanth's **typed** words.

## 6. Trust table

| Claim | Evidence type | Video? | Trust |
| --- | --- | --- | --- |
| 4-DOF design numbers (Sep) | calc + MuJoCo, matched within ~10% | no | Good for that (abandoned) design |
| 7-DOF needed for 90 deg flip (40/4/0) | kinematic test | no | Good (test index bug checked) |
| Oct Gazebo stand-up runs (1/3, 3/3, 2/3) | Gazebo, n = 1, suction weld | no reviewed video in sources | Moderate |
| Repo mass budget 5.05 kg / shoulder 4.91 vs 3.53 N m | calc | no | Moderate (arithmetic issues found 11-24) |
| 6-DOF not viable for W1/W2 (EXP-C) | kinematic, mesh checker validated 22/22 vs Gazebo contacts | no (EXP-V clips withdrawn) | Good as a geometric finding |
| Sharing adds +0 (EXP-B) | kinematic, capsule model | no | Moderate |
| Motors 6.94 kg two arms; j1 NEMA23 5.89 N m | calc, assumed motor specs | no | Moderate; confirm motor labels |
| Robot 13.31 kg added vs 5 kg; no layout stable on 152 poses; Option A/B numbers | calc (EXP-E audit, E2) | no | Moderate |
| EXP-F base fixes (+1.2 kg deck) | analytic only | no | Low-moderate |
| Corrected gear geometry, bearing failure | calc/CAD | no (video kinematic, rejected) | Moderate; bearing load uses an assumed limit |
| Grasps on real surfaces (EXP-G) | kinematic + Gazebo | yes, reviewed | Good |
| Coordination PASS x3 (EXP-H) | Gazebo | yes, reviewed contact sheets | Good |
| Cap 415-419 deg (EXP-H re-runs) | Gazebo, damping-only cap | yes (striped re-runs) | Motion: good. Task: easier-than-real cap |
| 1.5 N hand cannot turn 0.2 N m cap (peak 0.079) | Gazebo contact log + calc | yes | Good |
| Hand swap: cap +322.8 deg, 0.185 N m (I-1) | Gazebo, damping-only cap | yes | Moderate |
| Drawer 113.7/117 mm (I-2 run 2) | Gazebo, mu 1.5 bars | yes | Good |
| Any number from the 2026-11-27 interim report doc | mixed | | Check against this file; 12 deg is invalid there |
