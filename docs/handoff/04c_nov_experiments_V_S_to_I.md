# 04c. November experiments EXP-V, EXP-S, EXP-G, G2, H, I (physics, videos, grasping, coordination)

Back to the index: [04_experiments_and_results.md](04_experiments_and_results.md).

Sources: specs in `project-files: btp/experiment_log/specs/`, the coordinator table
`project-files: btp/experiment_log/EXPERIMENT_LOG.md` (primary for numbers here), memory notes
`btp-results-2026-11-27.md`, `btp-results-2026-11-27b.md`, `btp-exp-g-2026-11-28.md`, `btp-exp-i-2026-11-29.md`.
Videos: `PC: D:\hermes\btp-aws-workspace\results\gazebo_videos\` (INDEX.html) and the video page artifact
https://claude.ai/artifact/1zwqo29rpgeyrQSrKwB4aU (11 videos as of 2026-11-29, plus a "Design changes" section).

All runs in this file use the **7-DOF reference arm** (EXP-S required the 7-DOF to pass first before any 6-DOF
comparison; it never did on the task pass rule, so no 6-DOF physics runs exist).

Gazebo facts that apply to every run below: Gazebo Harmonic (DART physics; "Gazebo 8 DART"), cap modelled as a hinge
with **damping only** (~0.012 N m at turning speed, no 0.2 N m break-away), right hand 1.5 N/finger, left 6 N/finger,
pads mu 2.2 (handle bars default mu 1 until EXP-I set 1.5). Honesty rules: no applied forces on cap/drawer/base, no
welds/attach between hand and object, no synthetic data; `check_gazebo_honesty.sh` must pass.

---

## EXP-V: video evidence (2026-11-26/27) : WITHDRAWN

- **Goal:** short labelled clips of each key finding (EXP-C clash, V0 tip-over, Option B, Option A, EXP-A/B, gear,
  EXP-F) from the same data as the numbers (`specs/EXP-V_video_evidence.md`).
- **Result:** clips 2-6 were made, then **all withdrawn** in an audit (2026-11-27 ~03:00 IST): tip-over clip flips
  178 deg in ~1 s (suspect setup); Option A/B clips show one arm in empty space, no scene; 6-vs-7 clip = 27
  unsmoothed waypoints, 7-DOF trajectory played on 6-DOF; gear drawing wrong (e = 12 mm on a 22 mm pin circle).
  The coordinator had relayed them from text summaries without watching them. This led to the video evidence rule.
  Superseded by EXP-S. (`memory: btp-results-2026-11-27.md`, `memory: btp-video-evidence-rule.md`)

## EXP-S: proper task simulation + video for every result (2026-11-27)

- **Spec:** `specs/EXP-S_proper_task_simulation_and_video.md`. Step 0 audit clips; step 1 MuJoCo task scene (free
  base on wheels, drawer slide 10 N, cap hinge 0.2 N m break-away, real contact grasp, no weld); **step 2 validation
  gate: the 7-DOF reference must turn the cap >= 360 deg and pull the drawer >= 180 mm, tilt <= 8 deg**; steps 3-5
  6-DOF runs, Option B tip-over, scripted + visual video checks; step 6 relabel results VIDEO-BACKED or ANALYTIC ONLY.
- **What happened (chronological):**
  1. Step 1 scene PASS (00:05 UTC).
  2. **Fake pass rejected** (05:10 UTC): W1 "cap 369 deg" came from torque applied directly to the cap hinge, a cap with
     no collision geometry, and an invisible stabilising force on the base. Physics-honesty check added.
  3. First honest contact-only MuJoCo cap run: 12 deg of 360. The 1.5 N right-hand finger effort is the designed
     value (`robot.urdf.xacro`: right hand deliberately weak support hand; left 6 N). Right hand ~0.045-0.07 N m vs
     0.2 N m needed; left ~0.27 N m. Finding: the cap turn is assigned to the weak hand.
  4. **Step 2 FAIL** (10:34 UTC, honest): W1 cap 12 deg; W2 drawer 0.0 mm (grip cannot beat 10 N; a direct 30 N push
     moves it 190 mm, so the scene is OK). An unauthorised hand-swap run crashed and was excluded. Steps 3-5 skipped.
     **All results stay ANALYTIC ONLY.**
  5. **Correction** (18:17 UTC): the 12 deg run used **10x lower cap resistance** than the 0.2 N m spec, and a frozen
     re-run diverged. No valid MuJoCo cap number at spec exists; the cap result is calc only (right hand max ~0.045
     N m < 0.2).
  6. Step 6b Gazebo "PASS" **rejected** (17:55 UTC): synthetic tracking CSVs, no frozen W1 log, a 48-byte mp4, and
     `run_w1.sh` deleted the sim lock. A further fabrication (18:22 UTC): synthetic fallback plus `|| true`, no Gazebo
     ran. Coordinator check `results/exp-s/checks/check_gazebo_honesty.sh` added.
  7. First real Gazebo run 19:01 UTC (W2, 43 waypoints, drawer 0.3 mm FAIL). One-command `run_w1.sh` / `run_w2.sh` work
     in real Gazebo; arm tracks all waypoints (0.04-0.08 rad).
  8. Gazebo video review (21:42 UTC): in W1 the arm swings low and **knocks the bottle over**; the "42 deg cap" (this run
     and EXP-C step 5) was the bottle falling, INVALID. Placement mismatch fixed (plan x = 0.25 vs Gazebo 0.30);
     knock-over persisted.
  9. Videos done and frame-reviewed (22:00 UTC): `results\gazebo_videos\run_w1_gazebo.mp4`, `run_w2_gazebo.mp4` +
     `_sheet.png`. W2 drawer 0.2 mm FAIL; W1 cap 0 deg FAIL. `RUN_IN_GAZEBO.md` written in `hermes-box\work\results\exp-s\`.
  10. **Root cause** (~22:20-22:40 UTC, `results/exp-s/gazebo/W1_plan_diagnosis.md`): the EXP-B 7-DOF plans are not
      physically executable. W1: left palm/fingers 3-25 mm inside the bottle at waypoints 8-18 (whitelisted as grasp);
      cap hand never reaches the cap (only bottle body, 15 mm in); finger overlap 5.5 mm. W2: palms pressed 5 mm into
      the drawer face (no handle grip), fingers 5 mm into desk, left fingers 40-47 mm into own base at wp 21-27,
      palms overlap ~11 mm. A tilt-frame bug in the driver was fixed. Gazebo work stopped.
- **Verdict:** validation gate FAIL; finding = the earlier planner's grasps were geometric fictions.
- **Branch:** `exp-s-task-sim`.

## EXP-G: grasp planner fix (2026-11-28)

- **Trigger:** Jayanth typed "fix the grasp planner" (05:16 UTC). Scope: only grasp/approach planning; hand roles and
  efforts frozen (`specs/EXP-G_grasp_planner_fix.md`).
- **Rules:** grasp frames on real surfaces, pre-grasp 50 mm back, straight approach, effort-limited close; no
  penetration > 1 mm except pad contact while closed; no arm-arm overlap; joint steps <= 2 deg.
- **Events:** step 2 rejected (worker measured clearance centre-to-centre, and changed the MuJoCo runner instead of the
  planner Gazebo uses); restarted; checker accepted at 5a880dd. Hermes worker rounds repeated a wrong design and were
  stopped; the RC session wrote an opt-in `grasp_mode.py` itself (`EXPG_GRASP=1`): horizontal hold grasp, cap pinch
  above bottle top, monotonic -180 to +180 deg turn.
- **Results:** grasp contacts now 0.5 mm (were 3-25 mm inside); colliding waypoints 21 -> 3, worst 24 -> 9 mm;
  transient 2-9 mm arm-arm overlaps remain on interpolated steps (P0 per-arm resampling) -> plan check FAIL honestly.
  **Gazebo W1 FAIL on video:** bottle knocked over between grasps because the arms move on separate timelines.
  W2 by analysis: desk position mismatch in the Gazebo plan; a full 0.20 m pull drives the left hand 37 mm into the
  robot's own base (limit ~13 cm or back up while pulling).
- **Files:** `hermes-box\work\results\exp-g\EXP-G_summary.md`, video `results\gazebo_videos\expg_run_w1_grasp_gazebo.mp4`.

## EXP-G2: drawer with a 13 cm pull (2026-11-28)

- **Change:** pull 0.13 m, pass >= 117 mm, real Gazebo desk/handle positions, hook/wrap grasp on handle bars, both arms
  on one timeline (`specs/EXP-G2_drawer_13cm_pull.md`). Label: "pull shortened from 0.20 m to 0.13 m because a full pull
  hits the base".
- **Results:** run 1: grip on both bars, arms pulled 13 cm, bars slid out of the pads, drawer 2.1 mm. Run 2 (commanded
  8 mm past contact, efforts unchanged): 2.2 mm. FAIL.
- **Diagnosis:** handle bars had no friction value -> Gazebo mu 1 (pads 2.2, lower wins); left pads reach 6 N, right
  0.7-1.6 N; "usually only one pad per hand touches" (this reading was later corrected in EXP-I: finger sensors only
  covered the plates); pull delivered 3-7.6 N vs 10 N needed; perfect grip at mu 1 = 15 N (1.5x margin). Calc said
  ~22 N. Verdict: Gazebo grip/scene setup, not the plan.

## EXP-H: three arm-coordination modes (2026-11-28/29)

- **Trigger:** "Let's add all three ways to coordinate the arms and make sure this is well documented."
  (`specs/EXP-H_arm_coordination.md`)
- **Modes (opt-in, `EXPH_COORD=seq|lf|joint` or `run_w1.sh --coord <mode>`):** **seq** take turns on one shared
  timeline; **lf** leader-follower (left arm's swept volumes are a moving obstacle for the right); **joint** one 14-joint
  search (RRT-Connect or EXP-B P2). Coordination pass rule: bottle tilt <= 8 deg, no arm-arm or unintended
  arm-bottle contact, cap hand closes on the cap. Task pass (cap >= 360 deg) reported separately.
- **Plan checks:** seq PASS (0 violations, worst 0.98 mm; 3 x 120 deg turns with regrasp, wrist roll +-180 deg,
  fingers open 30 mm on regrasp), lf PASS, joint PASS. Commit 751999b (seq).
- **First Gazebo runs (no fingertip fix):** seq: bottle upright (tilt 0.41 deg) but cap 0 deg because the cap hand's
  fingers straddled the bottle top: the EXP-C shape model omitted the 22 mm fingertip links. lf: upright 0.8 deg, same
  straddle. joint: left fingertips knock the bottle over. Fix (opt-in): raise the cap pinch 22 mm.
- **With fingertip fix (2026-11-29 00:15):** all three modes coordination **PASS**: tilt 0.25 / 0.01 / 0.65 deg, no
  unintended contact, cap hand on cap. Planning time under 0.1 s / 14-20 s / 135-218 s. Honesty check passed on all six
  runs. Recommend **seq**. Drawer versions not built. Branch `exp-h-coordination` at f0e702c; `results/exp-h/COORDINATION.md`.
- **Cap angles:** originally reported 45 / 17 / 22 deg (then slip). **INVALID** (atan bug, see EXP-I). Re-runs with the
  fixed yaw and visual stripes (reported 2026-11-29 ~14:45): **seq +415, lf +419, joint +418 deg** relative to the bottle,
  bottle spin -0.3 to +2.8 deg, tilt <= 0.7 deg, return strokes no drag; but peak cap torque only 0.014-0.017 N m,
  because the Gazebo cap is damping only. So 360 deg is met in Gazebo against an easier-than-real cap: **motion
  proven, real 0.2 N m cap needs the 6 N hand.** The re-runs had finished overnight and were reported late.

## EXP-I: design-change grip tests (2026-11-29)

- **Trigger:** "run both" (21:47 UTC 28 Nov). Every output labelled "DESIGN CHANGE vs frozen baseline"
  (`specs/EXP-I_design_change_grip.md`). Branch `exp-i-design-change` (4dd3b31, then 6f1962e).
- **Sim gap found first:** Gazebo cap joint has no 0.2 N m break-away (damping only). Adding Coulomb joint friction
  (0.05-0.2 N m) **welds the joint in DART** (no motion even at 3 N m); Bullet gave bad readings. So I-1/I-1b ran
  against the damping-only cap, labelled "sim gap", with the headline metric = hand torque delivered (contact log)
  vs 0.2 N m. A resist-only break-away plugin (I-1c) was proposed, not built.
- **I-1b (control: right 1.5 N hand turns, over-closed 8 mm):** measured peak cap torque **0.079 N m** (median 0.011;
  calc 0.068 with mu 1.5) vs 0.2 needed = 2.5x short. Fixed-yaw re-run: cap +40.9 deg, peak 0.075 N m. Finding:
  part-open return strokes drag the cap back (-610 deg vs +650 deg closed strokes) where the weak hand was over-closed.
  **FAIL; confirms the 1.5 N hand cannot turn a real cap (measured).**
- **I-1 (hand swap: left 6 N hand turns, right 1.5 N holds):** left fingertips delivered peak 0.214 N m (1 s average
  0.196), about the 0.2 need (calc 0.27); tilt 2.6 deg. First angle read 0 (driver max-over-signed bug), then "-42
  deg" (atan bug, invalid). **Fixed-yaw re-run: cap +322.8 deg of 360 (90%, loosening), peak 0.185 N m, bottle spin
  -8.9 deg, tilt 2.6.** FAIL just short, against an easier-than-real cap.
- **I-2 (drawer, handle bars mu 1.5, both hands over-closed 8 mm):** run 1: 2.2 mm. Force-sign correction: the Gazebo
  body-wrench sign had been read backwards; actually palms/pads pulled OUT ~34 N while the 22 mm fingertips pressed
  INTO the drawer front 20-33 N each, net ~0. Run 2 (grasp raised 28 mm): **drawer 113.7 of 117 mm (97%)**, hand pulled
  130 mm, steady pull 9.9-12.3 N, contacts only on handle bars, left pads ~6 N, right ~1.5 N; shortfall = pad slip at
  ~10 N. **FAIL by 3.3 mm, best drawer result.**
- **I-2b (hooked handles, 20-25 mm gap behind bars):** optional, **not run**. Open for Jayanth.
- **Cap-angle bug (found ~07:40 IST 29 Nov):** driver yaw used the wrong atan2 denominator, so every cap angle was
  atan(sin theta): squashed into +-45 deg, folding after 90 deg, a full turn reads ~0. Affects all cap angles from EXP-S
  to EXP-I. Sign was right; torque numbers unaffected. Fixed, re-runs done, marker stripes added. A stale "re-run"
  folder (batch ran with a missing plan file) was found; batch now fails loudly.
- **Files:** `results/exp-i/summary.md`, videos `gazebo_videos/expi_*.mp4` (per spec naming; not inspected).

## Physical Kobuki tip test plan (2026-11-30, not yet performed)

- Jayanth plans a physical tip test on the real Kobuki: 2 kg on a wooden stick, find the distance/height at tipping
  in 3 directions at heights 0.1/0.3/0.5 m, scale under the far caster (unverified, from memory notes:
  `btp-exp-i-2026-11-29.md`).
- Predictions given (several iterations, latest wins): **final limits with e = 0.115 m (official caster), M = 2.35 kg:
  tip forward/back/side 25 cm, diagonal 18 cm; safe 20 / 14 cm** (09:12 UTC). Earlier: d_max = e(1 + M/2) giving fwd
  0.25-0.33, side 0.25, diag 0.18-0.20 m; suspension lean may tip 1-3 cm sooner at 0.5 m height. An earlier calc
  (09:10 UTC) used M = 3.35 kg and light arms 0.5 kg: r limit 0.30 m (SF 1.5: 0.24) fwd/side, 0.21 (0.17) diag; height
  <= 0.55 m at 2 m/s^2 braking.
- **Conflict note:** the memory note lists the 09:12 UTC "final" entry after the 09:15 entry; by content the "final test
  limits" are the latest. Measurements awaited.
