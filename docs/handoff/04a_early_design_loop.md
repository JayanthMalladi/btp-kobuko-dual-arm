# 04a. Early experiments: Sep 4-DOF design loop and Oct 7-DOF repo results

Back to the index: [04_experiments_and_results.md](04_experiments_and_results.md).

## Part 1: Sep 2026, 4-DOF floor-lift design loop (Python + MuJoCo, no hardware)

All run 2026-09-30. Code: `project-files: btp/sim/`; results: `project-files: btp/sim/results/`. Write-ups:
`project-files: btp/experiments.md` (per experiment) and `project-files: btp/answers.md` (answers to the guide's
questions). Note: the research plan named experiments E0.1-E7.2 (`memory: btp-research-plan-doc.md`); there is no
"E2" or "E5" alone, the IDs are E2.3, E3.1, E4, E5.1, E6.1, E7.2, E8.1-E8.3. Hardware experiments (E0.x, E2.1, E2.2,
E3.2, E4.1, E4.2, E5.2, E6.2, E7.1) were deferred and never run.

**Shared model** (`sim/btp_model.py`, `sim/design_eval.py`): Kobuki 2.35 kg, radius 0.176 m, contacts wheels y=+-0.115,
casters x=+0.115/-0.135, rated 5 kg. Link mass 0.30 kg/m. Squeeze grasp, friction must hold weight x 1.5 with mu 0.5.
Lift 8 cm. Tip-over check: centre of mass 1 cm inside the support diamond. Motors: lightest with continuous torque >=
load x 1.5. (`project-files: btp/experiments.md`)

### E3.1 Link sweep + E4 motor loop (`sim/e3_sweep.py`)
- Question: which link lengths and shoulder positions handle every object, and how heavy is the arm?
- Method: L1, L2 0.08-0.26 m; shoulder x -0.06..0.10; half-spacing 0.04..0.12; two grasp strategies, 2,500 designs each.
- Pass rule (set before): 100% of 12 objects grasped and lifted, tip margin >= 1 cm, motors exist.
- Result: squeeze 625 feasible, lightest arm 0.31 kg; pinch 193 feasible, lightest 0.38 kg; total arm length < 0.24 m
  cannot reach the floor. Chosen L1 0.12, L2 0.14 m. Motor loop converged in 2 iterations.
- Verdict: many lengths work; select by E6.1.

### E6.1 Is 4 DOF enough? (`sim/e6_dof.py`, `e_select.py`, `e6_final.py`)
- Method: random base stop errors at 6 levels, 1,000 trials per level. Pass rule: >= 90% at +-3 cm/+-8 deg.

| Layout | +-3 cm/8 deg | +-5 cm/12 deg | +-8 cm/20 deg | Arm kg |
| --- | --- | --- | --- | --- |
| Yaw-pitch-pitch-roll + pad | 100% | 100% | 91% | 0.40 |
| Yaw-pitch-pitch + pad | 92% | 65% | 34% | 0.33 |
| Yaw-pitch-pitch + gripper (top pinch) | 96% | 53% | 22% | 0.42 |
| Yaw-pitch-pitch-roll + gripper (5 DOF) | 99% | 63% | 35% | 0.49 |

- Verdict: 4 DOF enough if the 4th is a wrist roll and pads replace the gripper (D5). Needed guide approval; never
  confirmed before D15.

### E2.3 Payload and tip-over (`e2_e5.py`, `e2_e5b.py`, `e7_mujoco.py`)
- Result: total on base 2.2 kg (later 2.06 kg with real parts). Worst-case tip limit 1.65 kg (0.9 kg equipment guess),
  1.40 kg with real parts. Carry-pose tip 2.90 kg calc vs 2.8-2.9 kg MuJoCo. Braking tip limit 6.2 m/s^2 calc; in
  MuJoCo the object slips out at ~5 m/s^2 first.
- Verdict: Kobuki rating not binding; grip (1.1 kg) then tip-over bind.

### E5.1 Motor placement
- Result: elbow motor at joint, shoulder 0.795 N m, arm 0.402 kg; belt 0.765 N m, 0.462 kg; linkage 0.763 N m,
  0.458 kg. Pass rule: move only if shoulder torque drops >= 15% AND changes a motor choice or tip margin. Not met.
- Verdict: motors at joints (D4).

### E7.2 MuJoCo full lift (`e7_mujoco.py`)
- Setup: free base on 4 contact points; torque-limited servos; yaw commanded 3 cm past contact; mu 0.5; lift 8 cm; hold 3 s.
- Result: 0.5 kg box lifted 8.0 cm, slip 0.0 cm, base tilt 0.05 deg; shoulder 0.80 N m (calc 0.80), elbow 0.31 (calc
  0.35); widths 6/14/18 cm and heights 5/15 cm lifted; holds 1.0 kg, drops 1.2 kg (calc 1.10).
- Verdict: MuJoCo matched hand calcs within ~10%.

### E8.1-E8.3 Open-item checks (`e8_checks.py`, `results/e8_checks.json`)
- E8.1 friction: min mu 0.34 to hold 0.5 kg with no margin; published rubber-cardboard 0.5-0.8; MuJoCo lifts 1.0 kg at
  mu 0.5. Verdict: holds with SF 1.5 across the published range (D13).
- E8.2 power: 8 servos, hold 4.0-5.8 A, lift peak 4.4-6.3 A (straight-line current model, estimate). Verdict: Kobuki
  12 V/5 A port too small; separate 12 V supply (D12).
- E8.3 equipment: Pi 5 + RPLIDAR C1 + D435 + plate etc. 0.75 kg, tip limit 1.40 kg, total 2.06 kg (51% of 4 kg).
  Laptop pushes to 95%. (D10)
- Base accuracy (literature): SLAM alone 6.9-22.5 cm (Thakur 2020), camera approach 2.0-8.7 cm (Meng 2024).
  Verdict: camera-guided final approach required (D11).

Caveats (`project-files: btp/answers.md`): Kobuki wheels modelled rigid, CoM at geometric centre, motor speeds not
checked, several masses are estimates, friction not measured.

## Part 2: Oct 2026, the teammate's 7-DOF repo results (as recorded)

| Item | Result | Source | Caveat |
| --- | --- | --- | --- |
| Offline suites | 77 (pick-place) / 56 (reorient) / 26 (perceive) / 42 (navigate) pass on Python 3.12 at `d3ba899`; re-run 2026-10-08: 201 pass | `project-files: btp/repo_review.md`, `memory: btp-panel-prep-guides.md` | Python 3.11 fails on a 3.12-only multiline f-string (`flip_task.py` line 247) |
| DOF test (40 flip poses) | 6 joints 40/40, 5 joints 4/40, 4 joints 0/40; missing wrist angles 96/133/160 deg | report abstract, `memory: btp-panel-prep-guides.md` | `test_flip.py` indexed q[3]/q[5] of the 7-DOF solve (elbow and wrist pitch, not j4/j6); re-run with correct joints gives the same 4/40, 0/40 |
| 7th joint | Self-collision -19.6 mm (6-DOF, hand vs own forearm) -> +2.0 mm (7-DOF + forearm 28 -> 20 mm); arm-arm +5.6 -> +38.7 mm | `project-files: btp/experiment_log/specs/EXP-A_6dof_shared_info.md` (citing `DESIGN_7DOF.md` section 13), `memory: btp-deck-review.md` | Clearance at waypoints only |
| Gazebo runs 2026-10-06 (Dev) | Pick-place (section A): 1/3 placed correctly (bottle and can rolled +42/+46 mm radial, tol 15). Perceive (C): 3/3 upright. Navigate (D, first ever): 2/3 (can drift 0.093 m > 0.03). Reorient not in the logs. | `project-files: btp/report/gazebo_logs/terminal_logs_2026-10-06.md`, `btp/worklog.md` | One run each (n=1); suction is a DetachableJoint weld; verify_node uses Gazebo ground truth |
| Mass/torque budget | 5.05 kg on a 5 kg rating with box held; shoulder 4.91 N m needed vs 3.53 N m continuous (= stall/3 assumption); forward tip margin negative at full extension with the real caster (+23 mm stand-up, -22 mm full loaded extension, inferred by shifting the edge) | report abstract, `project-files: btp/worklog.md` 2026-10-05, `project-files: btp/repo_review.md` | Link masses in sim 5-10x too light; local review found budget arithmetic errors (items sum 4.93 vs 4.55 kg) |
| Localisation | Wall-fit arrivals within ~1 mm though odometry drifted up to 1.36 m in Gazebo | report abstract | Noise-free simulated LiDAR in a known rectangular room |

What the panel-prep audit found about overclaims is in [05_trust_and_caveats.md](05_trust_and_caveats.md).
