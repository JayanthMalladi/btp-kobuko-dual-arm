# Verification plan for the 7-DOF design

Written 2026-10-05. Goal: turn every claim in the B.Tech report into evidence you produced yourself, ending in a results pack the guide can check. Do the steps in order; each one has a "done when" test. Task ids (T0.1 etc.) are from the repo's `tasks/TACTICAL_NEXT_STEPS.md`.

## Step 0. Set up (half a day)
- You need a machine with Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic and Python 3.12. If your teammate already has the "test laptop" set up, use it.
- Clone `JayanthMalladi/btp-kobuko-dual-arm`, then `git init` it properly and commit (T5.1). From now on, every change is one commit.
- **Done when:** `ros2 --version` and `gz sim --version` work, and the repo is in git.

## Step 1. Reproduce the offline results (1 hour)
- In each of the four `*-7dof/src/<package>/` folders run `python3.12 test/test_*.py` and `python3.12 test/harness.py`.
- **Done when:** you get 77 / 56 / 26 / 42 checks passing and every harness passing. Save the output to `results/offline_baseline.txt`. This backs report Table 3.1.

## Step 2. Fix the known model errors (1 day)
1. Caster position: `*/src/*_description/urdf/base.xacro` line 131 puts the front caster at x = 0.15. Change the front caster to 0.115 and the rear to -0.135 (Kobuki URDF). Do it in all four sections.
2. Mass budget: `mass_budget_7dof.py` line 65 uses `FRONT, REAR = 0.140, -0.140`. Change it to 0.115, -0.135 and re-run.
3. Link masses: the simulated links are 5-10x too light. Set them from the part list in `MASS_BUDGET_7DOF.md` section 18a.
4. Re-run Step 1.
- **Done when:** the script prints the corrected tipping margins (expect about +23 mm at stand-up and about -22 mm at full loaded extension), and the suites still pass. Any suite that now fails is a real finding: write it down.
- This replaces the "inferred, not re-simulated" caveat in report section 3.8 with a measured number.

## Step 3. Make every check able to fail (2 days)
- Do T1.1 to T1.8 from the repo plan (checks that currently always pass, e.g. `stand_up()` always returns True, the harness's fake contact sensor is always on).
- Run `navigate-7dof/src/navigate_behavior/test/mutate.py`, which breaks the code on purpose; then add the same for the fixed-base sections (T1.11).
- **Done when:** every mutation is caught by at least one failing check.

## Step 4. Safety limits (half a day)
- T2.1 deceleration limit on the base, T2.2 command watchdog, T2.4 software reach limit (refuse a loaded hand beyond 0.45 m; with the corrected caster you may need a smaller limit, so take it from Step 2's numbers).
- **Done when:** a test asking for a 0.48 m loaded pose is refused, and killing the task node mid-drive stops the base within 0.3 s.

## Step 5. Gazebo runs (2-3 days)
Run each section three times. Each run ends with verify_node's PASS/FAIL table; save the log, the verify table and a screen recording.
1. `reorient-7dof`: both objects standing (not yet confirmed at 7 DOF).
2. `pick-place-7dof`: all three objects on the shelf.
3. `perceive-7dof`: camera finds each object and decides place or flip.
4. `navigate-7dof`: the first Gazebo run ever (T0.1), with per-phase timing in the log (T0.2) and a `ros2 bag record -a`.
- **Done when:** a results table lists, per run: objects standing, tilt, drift, worst wrist force, worst clearance, run time. This backs report sections 3.2 and 3.5.

## Step 6. Robustness study (1-2 days)
- Define the KPIs (T0.3): success rate over 20 random layouts, time per object, worst wrist force, worst clearance.
- Run 20 random object positions and angles in the harness, then a smaller set (5) in Gazebo. The development log says a random-angle trial is the highest-value test left (it would have caught the 53 degree box bug).
- **Done when:** you have a success rate with a sample size, not one good run.

## Step 7. Hardware sizing on paper (1 day)
- Size the shoulder counterbalance spring: it must cancel 50-80% of the 4.91 N·m static load so the XM540 (3.53 N·m continuous) is inside its rating.
- Pick the separate actuator battery: about 76 W, so about 5.1 A at 14.8 V, for at least 23 min.
- **Done when:** both are a short calculation in `results/` with a source for each rating.

## Step 8. Evidence pack for the guide
- One folder `results/` with: the offline baseline, the corrected mass budget output, the Gazebo results table and videos, the random-layout success rate, and the spring and battery sizing.
- Update report sections 3.2, 3.5 and 3.8 with the measured numbers and remove the "not re-simulated" caveats.
- Bench test (later, needs hardware): build one arm and measure shoulder torque, backlash and tracking lag against the simulation.

Rough total: about 2 weeks of focused work before hardware.
