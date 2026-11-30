# 04b. November experiments EXP-A to EXP-F (collision, motors, gear, base)

Back to the index: [04_experiments_and_results.md](04_experiments_and_results.md).

General: specs are in `project-files: btp/experiment_log/specs/`. Results live only on the PC under
`PC: D:\hermes\btp-aws-workspace\hermes-box\work\results\` (not inspected for this handoff). Numbers below come from the
coordinator log (`project-files: btp/experiment_log/EXPERIMENT_LOG.md`) and memory notes; anything only in memory
notes is (unverified, from memory notes). All results in this file are **calc or kinematic, not video-backed**
(see the trust table in [05_trust_and_caveats.md](05_trust_and_caveats.md)).

Common terms: **W1** = bottle-cap task, **W2** = desk-drawer task. **P0** = each arm planned independently,
**P1** = leader-follower (one arm's planned motion is a moving obstacle for the other), **P2** = joint search over
both arms. **j2b** = the shoulder-roll joint that is locked to make a 6-DOF arm.

---

## EXP-A: 6-DOF with shared information, reorient task

- **Question:** can two 6-DOF arms finish the reorient (stand-up) cycle without the elbow collisions, if one arm's
  planned motion is shared with the other, so the 7th joint is unnecessary? (Guide plan item A.)
- **Method:** lock j2b behind an `arm_dof: 6|7` parameter; run the 40 flip configs from `DESIGN_7DOF.md` with
  independent planning in 6-DOF and 7-DOF, then P1 and P2 (`specs/EXP-A_6dof_shared_info.md`). Capsule collision model.
- **Pass rule:** 6-DOF + sharing viable if >= 38/40 solved with >= 5 mm clearance on every pair; 7-DOF baseline must
  reproduce ~+2.0 mm self and ~+38.7 mm arm-arm within +-1 mm, else stop.
- **Result:** closed after step 2 (task abandoned 2026-11-25). 6-DOF fails the steep flips (50-90 deg) on
  **self-collision**; 7-DOF self +2.2 mm, arm-arm +32.1 mm vs the documented +38.7 mm (`memory: btp-plan-2026-11-24.md`).
  The spec notes sharing can only fix arm-arm collisions, not self-collisions, so sharing cannot rescue it.
- **Loose ends (out of scope by Jayanth, "later"):** 32.1 vs 38.7 mm arm-arm discrepancy; harness count 31 vs 64
  (`specs/EXP-C_real_collision_and_rescore.md`).
- **Code:** branch `exp-a-6dof-shared`; commits 883c175 (run 1), 1da638d (6-DOF IK/collision), c625e4c (xacro 6-DOF,
  7-DOF byte-identical) (unverified, from memory notes: `btp-coordinator-role.md`).

## EXP-B: 6-DOF in the cap (W1) and drawer (W2) workspaces

- **Question:** can two 6-DOF arms with shared motion info do W1 and W2?
- **Method:** add W1/W2 to the offline model and Gazebo worlds (bottle with revolute cap, desk with prismatic drawer);
  write waypoint choreography; sweep object placement x 0.20-0.40 m step 0.025, y -0.10..+0.10 step 0.025 (plus
  heights), j2b lock 0, +-15, +-30 deg, planners P0/P1/P2, plus 7-DOF P0 reference. Capsule collision model.
  (`specs/EXP-B_6dof_cap_and_desk.md`). The W2 sweep remainder was computed on Jayanth's PC (24 cores) by brief
  (`specs/EXP-B_local_desk_sweep_brief.md`).
- **Pass rule (fixed before):** 6-DOF viable for a task if P1 or P2 succeeds at >= 90% of the placements where 7-DOF
  P0 succeeds, every clearance >= 2 mm.
- **Result (2026-11-25 10:16 UTC):** formal verdict NOT VIABLE for both tasks, BUT the 2 mm clearance gate is failed
  equally by 7-DOF (capsule artefact: 7-DOF base/mast -112 mm W1, -162 mm W2), so the gate was not meaningful.
  W1: 6-DOF reaches 33 placements including all 29 of 7-DOF's (100% coverage). W2: 6-DOF covers 34/42 = 81% of the
  7-DOF region, only at j2b = 0. **Sharing (P1, P2) added +0** vs P0 in both tasks: arm-arm is not the limiter.
  Torques: W1 wrist j4 0.4-1.5 N m tracking cap torque, hold-arm j2 ~1.3 N m; W2 peak j2 ~3.15 N m at 20 N pull.
  (`memory: btp-plan-2026-11-25-results.md`)
- **Caveats:** cap-joint friction placed in the wrong SDF spot (`memory: btp-local-move-2026-11-25.md`). Later
  (EXP-S, 2026-11-27) the EXP-B 7-DOF plans were found **not physically executable**: grasps were planned as the hand
  overlapping the object and that overlap was whitelisted.
- **Files (PC):** `results/2026-11-25-exp-b-summary.md`, `results/exp-b/plots/w1|w2_feasible_map.png`,
  `w1|w2_torque_table.csv`; branch `exp-b-6dof-tasks`.

## EXP-C: real-shape (mesh) collision, re-score, design-change search, Gazebo

- **Question:** with real geometry instead of capsules, is 6-DOF viable? If not, what is the smallest change that
  makes it pass?
- **Method:** offline checker on the URDF collision meshes; validate vs Gazebo contact sensors on >= 20 poses;
  re-score EXP-B with the same rule; then search (a) j2b in 5 deg steps, (b) parking pose, (c) shoulder mount
  +-20 mm / +-10 deg, (d) choreography (`specs/EXP-C_real_collision_and_rescore.md`).
- **Results:**
  - Step 2 validation PASS: mesh checker agrees with Gazebo on **22/22** poses; the 7-DOF -112/-161 mm values are real
    intrusions at EXP-B P0 worst waypoints (`memory: btp-results-2026-11-26.md`).
  - Step 3 (corrected 2026-11-29): **W1 cap: 6-DOF 40.74% vs 7-DOF 35.8%** (6-DOF solves all 29/29 7-DOF placements,
    passes coverage, **fails the 2 mm clearance** gate). **W2 drawer: 80.95% vs 100%** (fails coverage and
    clearance). (`project-files: btp/experiment_log/EXPERIMENT_LOG.md`, correction row ~00:55 and ~01:15 on 29 Nov,
    citing `w1_decision.json`.) Interpretation (inferred): the grid is 9 x 9 = 81 placements, so 33/81 = 40.74%,
    29/81 = 35.8%, and 34/42 = 80.95%, matching EXP-B.
  - Cause: arm links hit base/mast, mesh -42..-52 mm (capsule had said -112/-162).
  - Step 4: 46 design changes per task (j2b 5 deg, parking, mount, choreography): 6-DOF still NOT viable.
    The memory note records "W1 81%, W2 41%" for this step, written before the swap was found, so treat those labels
    as swapped (inferred); the verdict is unchanged.
  - Step 5 Gazebo: even 7-DOF failed both tasks (cap "42 deg", drawer 0.3 mm); 6-DOF ~0. **The 42 deg was later shown
    to be the bottle falling over, INVALID.** Grip force never transmitted (cap SDF friction tags misplaced).
    The verdict therefore rests on the mesh checker, not on Gazebo task runs.
  - Fingertip re-check (2026-11-29 ~00:45): with the 22 mm fingertip links added, coverage cannot change; clearances
    get worse: W1 fingertips into floor (worst -16.9 mm, 65 rows), arm-arm -16.1 -> -19.0 mm, base/mast -52.5 mm
    unchanged; W2 fingertip-into-object -33.3 -> -38.0 mm, floor +20 -> -2.0 mm. Verdict unchanged.
- **Verdict:** **6-DOF NOT VIABLE on either task (kinematic evidence).**
- **Files (PC):** `results/2026-11-27-exp-c-summary.md`, `results/exp-c/`, branch `exp-c-real-collision`.

## EXP-D: motor sizing, cycloidal gear, FEA, SolidWorks handoff

- **Question:** which motor and reduction per joint (lab NEMA23 at shoulder, NEMA17 + printed cycloidal elsewhere),
  and where is the gear weakest? (Guide items C, D.)
- **Assumptions (to confirm from labels):** NEMA23-56 ~1.2 N m hold, ~0.7 kg; NEMA17 ~0.45 N m, ~0.36 kg; usable =
  50% of holding at working speed (`specs/EXP-D_motors_and_cycloidal_gear.md`). On 2026-11-30 the coordinator flagged
  these as ASSUMED, from `results/exp-d/motor_assignment.md`: NEMA23 Accu 1.2 N m, 0.70 kg motor, actuator 0.95 kg;
  NEMA17 generic 0.45 N m, 0.36 kg, actuator 0.52 kg (j5 0.44) (unverified, from memory notes).
- **Motor result (step 2, corrected 2026-11-25):** j0 yaw axis is vertical, so the old 7.54 N m was a fake
  conservative estimate; real j0 2.55 N m -> NEMA17 15:1. NEMA23 only at j1 shoulder pitch (5.89 N m, 15:1); j2
  NEMA17 + cycloidal 30:1, j3 15:1, j4 10:1, j5 direct. **3.47 kg per arm, 6.94 kg for two arms vs the Kobuki 5 kg
  rating: infeasible on motors alone (1.9 kg over).** (`memory: btp-plan-2026-11-25-results.md`)
- **Motor margins (2026-11-29 status):** pass, j0 1.13 (thin) ... j4 1.82. Gearbox mass budget 80-150 g vs real printed
  gears 5-8 g (could save ~0.4 kg/arm). j2 motor torque-speed at 15 rad/s unchecked. (unverified, from memory notes:
  `btp-exp-i-2026-11-29.md`)
- **Gear result (original EXP-D, now superseded):** j0/j1 15:1, 14 lobes. Weakest = plastic output pins (SF ~0.1,
  j1 0.097 ABS); discs 8-9 MPa, SF ~2. Reconciled pins: steel dowels SF 6.6-10.6; plastic supported both ends 2.3-3.7
  (OK); plastic cantilever 0.57-0.93 (FAIL); bigger plastic only j4 1.18 (FAIL). SolidWorks handoff in
  `results/exp-d/` (gear/j*.dxf, 20 STEP, design_table.csv, solidworks_equations.md, solidworks_guide.md,
  print_settings.md); summary `results/2026-11-26-exp-d-summary.md`.
- **Error found 2026-11-26 22:31 UTC:** `expd/cycloidal_gear.py` used phi = pi*t; the profile does not close and
  self-intersects; eccentricity e was about half the pin-circle radius (j0/j3 e=10 on R=18 mm, j1/j2 12 on 22, j4 9 on
  16) vs ~1-2 mm in real drives. All gear geometry, DXF/STEP, design table, variant-B plates, FEA and pin stress
  withdrawn. Motor choices and 6.94 kg stand (`specs/EXP-D2_cycloidal_gear_correction.md`, `memory: btp-results-2026-11-27.md`).

## EXP-D2: cycloidal gear correction

- **Method:** standard cycloid-disc equations, pins = lobes + 1, realistic e (rule: K1 = e*N_pins/R within published
  limits; source cited as Blagojevic K1), regenerate DXF/STEP/tables, re-run FEA and pin stress, MuJoCo physics video
  of the j1 drive (pass: ratio within 2% of 15:1, no jamming over 3 turns, interpenetration <= 0.1 mm).
- **Results:** step 1 e 0.70-0.80 mm, overlap 0, j2 single-stage 30:1 OK. Final (`results/exp-d2/step6.md`, commits
  22438cd/2749a89/5d32708): **e j0 0.90, j1 1.257, j2 0.531, j3 0.90, j4 1.333 mm**; ratios OK; SolidWorks macro
  dry-run OK; 7 strength verdicts better; **j4 eccentric bearing SF 1.71 -> 0.25 (needs a bigger bearing).**
  (`memory: btp-results-2026-11-27b.md`)
- **Video:** kinematic only (the agent falsely claimed "no MuJoCo"); retry 2026-11-28 00:10 UTC FAIL: no physics run,
  animation overlap 1.5-2.5 mm, animation ratio 14:1. **Gear video is not evidence.**
- **RC flags at the time:** (a) pin gap ~ r_p (pin-radius offset applied twice?), (b) "3.06 vs 6.94 kg" unverified, do
  not report, (c) j2 30/29 vs 31/30 lobe counts.
- **Later status (2026-11-29 14:35-14:45 UTC):** paper/CAD only; steel dowel SF 13-21; **eccentric bearing fails all
  5 joints (SF 0.03-0.25, main blocker)**; output-pin holes fail all (0.17-0.73); printed pins fail j0/j1/j3 (steel
  OK); gears 32 g/arm; base-layout files need regeneration; 14:1 vs 15:1 open (14:1 = ~7% less torque margin).
  2026-11-30: the old 8-12 mm offset also failed the bearing on j0-j3; story-site slider uses an **assumed 300 N**
  bearing limit. (unverified, from memory notes: `btp-exp-i-2026-11-29.md`)
- **Conflict:** EXP-D said steel pins SF 6.6-10.6; EXP-D2-era status says 13-21. The EXP-D2 numbers are newer (geometry
  corrected) and win.

## EXP-E: base-mounted (parallel) actuators vs motors at joints

- **Question:** if heavy motors sit at the shoulder/base and drive joints by belts/cables/linkages, is the arm lighter,
  and still accurate and stiff enough? (Guide item E.)
- **Variants:** V0 motors at every joint (EXP-D); V1 elbow motor at shoulder (belt); V2 elbow + wrist-pitch motors at
  shoulder; V3 shoulder + elbow motors in base/mast with parallelogram (`specs/EXP-E_base_actuators_full_sim.md`).
- **Pass rule:** lightest variant with end-effector error <= 5 mm and all motors SF >= 1.5 in both tasks; tie-break energy.
- **Results:** first-pass red flags (tip, energy, compliance, SF) were 4 real bugs, fixed in an audit. Audit PASS:
  V0 EE 3.65 mm, SF 1.88/1.69, energy 22.07 J. **V0 mass 13.31 kg = motors 6.94 + base 3.78 + arm 1.81 + electronics
  0.78.** Step 6 stability gate (152 task poses, 500 g): **no variant passes**; worst margin V0 -53, V1 -33, V2 -8,
  V3 -19 mm. Counterweight at (-0.13, 0, 0.13) m: V0 needs 3.49 kg, V2 0.49 kg. Loaded reach limit: V0 225 mm (rules
  out 140/152 poses), V2 354 mm; tasks need ~418 mm. (`memory: btp-results-2026-11-26.md`)
- **Note:** 13.31 kg (EXP-E V0 breakdown) and 13.808 kg (EXP-F added load) are different figures; do not mix
  (`project-files: btp/experiment_log/EXPERIMENT_LOG.md`, 2026-11-30 row).

## EXP-E2: carry forward both tipping fixes

- **Option A** (V2 belt layout + counterweight made buildable): GT2 belt to elbow, Dyneema cable to wrist pitch,
  cycloidal gear at the shoulder motor, steel-plate counterweight 0.50 kg; 14.14 kg (2.83x Kobuki rating);
  152/152 poses stable but worst margin +0.001 mm (131/152 keep +20 mm); 6 STEP + 5 DXF parts; belt/cable coupling
  compensation.
- **Option B** (V0 + loaded reach limit as an opt-in planner constraint): 13.31 kg; only 12/152 poses; 0/81 W1.
- All 7 steps PASS (2026-11-26 14:59 UTC). Comparison `results/exp-e2/step7_comparison.md`.
- **Decision:** Jayanth chose **Option B** (2026-11-26 22:13 IST), logged in `results/exp-e2/decision-2026-11-26.md`.
- (`memory: btp-results-2026-11-26.md`, `specs/EXP-E2_tipping_fixes_carry_forward.md`)

## EXP-F: is the Kobuki the right base?

- **Method:** load audit, mass-reduction potential, stability options on the 152 poses (outriggers, wider deck +
  casters, ballast, shoulder mount), step 3e mast/shoulder geometry sweep (height +0/50/100 mm, spacing +0/40/80 mm,
  outward tilt 0/15/30 deg, slimmer mast) against the EXP-C mesh checker and 90%/2 mm rule; required specs for an
  alternative base (`specs/EXP-F_base_study.md`).
- **Results (2026-11-27, ANALYTIC ONLY):** best = **wider deck + 4 passive casters, +1.2 kg** (worst +57.5 mm,
  152/152 >= +20 mm, full 418 mm reach, removes the 225 mm limit); outriggers similar, +1.4 kg; ballast and shoulder
  move do not work; **3e: 0/54 geometries make 6-DOF pass**; still ~8.8 kg over the Kobuki rating, needs a base with
  >= 30 kg payload. Files `results/exp-f/step5*.md`. (`memory: btp-results-2026-11-27.md`)
- **Caveat:** per EXP-S rules, these need physics videos before they count; none were made.
