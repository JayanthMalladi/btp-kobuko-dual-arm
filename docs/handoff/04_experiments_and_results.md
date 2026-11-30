# 04. Experiments and results: index

Read [05_trust_and_caveats.md](05_trust_and_caveats.md) first. "Evidence type" uses: **calc** (hand calculation /
analytic script), **kinematic** (geometry/IK/collision check, no physics), **MuJoCo** or **Gazebo** (physics sim),
**video** (a reviewed video exists). Details per experiment are in three files:

- [04a_early_design_loop.md](04a_early_design_loop.md): Sep 2026 4-DOF study (E2.3-E8.3) and Oct 2026 7-DOF repo results.
- [04b_nov_experiments_A_to_F.md](04b_nov_experiments_A_to_F.md): EXP-A, B, C, D, D2, E, E2, F.
- [04c_nov_experiments_V_S_to_I.md](04c_nov_experiments_V_S_to_I.md): EXP-V, S, G, G2, H, I, and the 30 Nov physical tip-test plan.

## Summary table

| ID | Date | Question (short) | Evidence type | Verdict | Detail |
| --- | --- | --- | --- | --- | --- |
| E2.3 | 2026-09-30 | Payload and tip-over limits of the 4-DOF design | calc + MuJoCo | Rating not binding; grip 1.1 kg, tip 1.40-1.65 kg bind | [04a](04a_early_design_loop.md) |
| E3.1 + E4 | 2026-09-30 | Link lengths, shoulder placement, motor sizing | calc (2,500 designs per grasp style) | Squeeze 625 feasible, lightest 0.31 kg | [04a](04a_early_design_loop.md) |
| E5.1 | 2026-09-30 | Motors at joints vs shoulder | calc | Keep at joints (fails 15% rule) | [04a](04a_early_design_loop.md) |
| E6.1 | 2026-09-30 | Is 4 DOF enough (tolerance to base error) | Monte Carlo calc | Yes with wrist roll + pads (100% at +-5 cm/+-12 deg) | [04a](04a_early_design_loop.md) |
| E7.2 | 2026-09-30 | Full two-arm floor lift | MuJoCo | Lifted 0.5 kg, matched calc within ~10% | [04a](04a_early_design_loop.md) |
| E8.1-E8.3 | 2026-09-30 | Pad friction, servo power, real equipment | calc + MuJoCo | Holds across mu 0.5-0.8; needs separate 12 V supply; 0.75 kg equipment | [04a](04a_early_design_loop.md) |
| Repo offline suites | 2026-10-02, 2026-10-08 | 7-DOF repo checks | kinematic tests | 77/56/26/42 pass (201) | [04a](04a_early_design_loop.md) |
| Repo Gazebo runs | 2026-10-06 | 7-DOF sections in Gazebo (one run each) | Gazebo (suction = weld) | pick-place 1/3, perceive 3/3, navigate 2/3 | [04a](04a_early_design_loop.md) |
| EXP-A | 2026-11-24/25 | Can 6-DOF + shared info avoid elbow collisions in the reorient task? | kinematic (capsules) | 6-DOF fails steep flips 50-90 deg on self-collision (sharing cannot fix self-collision). Closed after step 2. | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-B | 2026-11-25 | 6-DOF in cap (W1) and drawer (W2) tasks, planners P0/P1/P2 | kinematic (capsules) | NOT VIABLE by rule, but clearance gate meaningless (7-DOF fails too). Sharing adds +0. | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-C | 2026-11-25/26 | Re-score with real mesh collision, find smallest design change | kinematic (mesh), checker validated 22/22 vs Gazebo contacts | **6-DOF NOT viable on both tasks**; arm hits base/mast 42-52 mm; 46 design changes do not fix it | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-D | 2026-11-25/26 | Motor sizing + cycloidal gear + FEA + SolidWorks files | calc | Motors chosen (6.94 kg for two arms); gear geometry later found WRONG | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-D2 | 2026-11-27 | Correct the cycloidal gear | calc / CAD | Geometry fixed (e 0.53-1.33 mm); eccentric bearing fails (j4 SF 0.25; later all joints 0.03-0.25); gear video not physics | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-E | 2026-11-25/26 | Base-mounted actuators V0-V3 | calc + MuJoCo (after audit) | No variant passes 152-pose stability gate (V0 worst -53 mm) | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-E2 | 2026-11-26 | Option A (belt + counterweight) vs B (reach limit) | calc | A: 152/152 stable at ~0 mm margin, 14.14 kg; B: 12/152 poses. **B chosen.** | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-F | 2026-11-26/27 | Is the Kobuki the right base? | calc (analytic only) | Best fix wider deck + 4 casters (+1.2 kg); 0/54 mast geometries rescue 6-DOF; ~8.8 kg over rating | [04b](04b_nov_experiments_A_to_F.md) |
| EXP-V | 2026-11-26/27 | Video evidence of findings | kinematic replays | All clips 2-6 **withdrawn** | [04c](04c_nov_experiments_V_S_to_I.md) |
| EXP-S | 2026-11-27 | Proper physics task sim; 7-DOF validation gate | MuJoCo + Gazebo + video | 7-DOF gate **FAIL** (honest); fake passes rejected; plans found not physically executable | [04c](04c_nov_experiments_V_S_to_I.md) |
| EXP-G | 2026-11-28 | Fix grasp planner | kinematic + Gazebo + video | Grasps fixed (contacts 0.5 mm); W1 Gazebo FAIL (arms on separate timelines) | [04c](04c_nov_experiments_V_S_to_I.md) |
| EXP-G2 | 2026-11-28 | Drawer with 13 cm pull | Gazebo + video | FAIL (2.1-2.2 mm); grip/scene modelling cause | [04c](04c_nov_experiments_V_S_to_I.md) |
| EXP-H | 2026-11-28/29 | Three arm-coordination modes | kinematic + Gazebo + video | Coordination PASS x3 (with fingertip fix); cap task against damping-only cap reaches 415-419 deg (after angle fix) but torque far below real cap | [04c](04c_nov_experiments_V_S_to_I.md) |
| EXP-I | 2026-11-29 | Design changes: hand swap (cap), handle friction (drawer) | Gazebo + video | Both FAIL narrowly: cap +322.8 deg (90%) with peak 0.185 N m; drawer 113.7/117 mm (97%) | [04c](04c_nov_experiments_V_S_to_I.md) |
| Tip test plan | 2026-11-30 | Physical Kobuki tip-over with 2 kg on a stick | calc prediction, test not yet done | Predicted tip 25 cm fwd/back/side, 18 cm diagonal | [04c](04c_nov_experiments_V_S_to_I.md) |

## Overall conclusions (as of 2026-11-30)

1. **6-DOF (j2b locked) is not viable** for cap or drawer on this Kobuki layout under the fixed rule (>= 90% of the
   7-DOF region, every clearance >= 2 mm). Blocker: arm links hit base/mast; sharing motion info adds nothing
   because arm-arm is not the limiting factor. Evidence is kinematic (mesh checker validated against Gazebo contacts),
   not task execution. (EXP-B, EXP-C)
2. **The robot is far too heavy for the Kobuki**: V0 adds 13.31 kg vs a 5 kg rating (EXP-E); EXP-F says ~8.8 kg over
   even after fixes and a base with >= 30 kg payload is needed. Stability needs a reach limit (225 mm) or a wider
   footprint. All analytic.
3. **Printed cycloidal gear is not yet buildable**: eccentric bearing fails on all joints, output-pin holes fail,
   printed pins fail on j0/j1/j3; steel dowels OK. Paper/CAD only.
4. **In Gazebo, motion is solved, grip is not**: with coordinated (take-turns) planning and correct grasps, the
   7-DOF reference keeps the bottle upright and hands land on cap and handles. Both tasks fail on grip force: the
   1.5 N right hand cannot turn a 0.2 N m cap (measured peak 0.079 N m); the 6 N left hand nearly can (0.17-0.21 N m).
   The Gazebo cap is easier than real (no break-away torque, damping only), because Coulomb joint friction welds the
   joint in DART.
