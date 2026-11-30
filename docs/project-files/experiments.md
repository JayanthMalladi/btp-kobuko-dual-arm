# Experiment log

Hardware experiments are deferred. Everything below was run in simulation or on paper on 2026-09-30.
Code: `sim/` (run from inside `sim/` with `python3 <script>.py`). Results: `sim/results/`.

| ID | Name | Type | Feeds | Status |
| --- | --- | --- | --- | --- |
| E2.3 | Payload and tip-over limits | Calc + MuJoCo | D1, D10 | Done |
| E3.1 | Link length / shoulder placement sweep | Calc (5,000 designs) | D2 | Done |
| E4 | Motor sizing loop | Calc | D3 | Done |
| E5.1 | Motors at joints vs at shoulder | Calc | D4 | Done |
| E6.1 | Is 4 DOF enough: tolerance to base error | Monte Carlo (1,000 trials/level) | D5, D8, D11 | Done |
| E7.2 | Full two-arm floor lift | MuJoCo | all | Done |
| E8.1 | Pad friction sweep (0.25-0.8) | Calc + MuJoCo | D1, D13 | Done |
| E8.2 | Servo current / power budget | MuJoCo torques + datasheet currents | D12 | Done |
| E8.3 | Real equipment masses and layouts | Calc | D1, D10 | Done |
| Hardware (E0.x, E2.1, E2.2, E3.2, E4.1, E4.2, E5.2, E6.2, E7.1) | | Hardware | | Deferred |
| New: pad friction tilt test | Measure pad-object friction coefficient | Bench (no robot needed) | D1, D3 | Suggested |

---

## Model used by all experiments (`sim/btp_model.py`, `sim/design_eval.py`)
- Kobuki: 2.35 kg, radius 0.176 m, contacts from URDF (wheels y=+-0.115, casters x=+0.115/-0.135). Rated payload 5 kg.
- Arm: yaw at shoulder, shoulder pitch, elbow pitch, optional wrist, pad or gripper at tip. Link mass 0.30 kg/m.
- Grasp (squeeze): pads on the object's side faces; squeeze force is perpendicular to each arm's vertical plane so it is taken by the yaw joint; friction must hold weight x 1.5 with mu = 0.5, reduced when the pad is misaligned.
- Base may stop 2 to 16 cm from the object (safest feasible stop chosen). Lift = 8 cm. Tip-over check: combined centre of mass must stay 1 cm inside the support diamond.
- Motors: lightest with continuous torque >= load x 1.5 (squeeze load already includes 1.5).

## E3.1 Link sweep (+ E4 loop) - `e3_sweep.py`
- **Question:** which link lengths / shoulder positions handle every object, and how heavy is the arm?
- **Variables:** L1, L2 0.08-0.26 m (0.02 steps); shoulder x -0.06..0.10; half-spacing 0.04..0.12. Two grasp strategies. 2,500 designs each.
- **Success rule (set before):** 100% of 12 objects (4 widths x 3 heights) grasped and lifted, tip margin >= 1 cm, motors exist.
- **Results:** squeeze: 625 feasible designs, lightest arm 0.31 kg. Pinch: 193 feasible, lightest 0.38 kg. Total arm length < 0.24 m cannot reach the floor. Figure: `results/fig_e3_linkmap.png`.
- **Conclusion:** many lengths work; choose with the tolerance study (E6.1).

## E6.1 DOF / tolerance - `e6_dof.py`, `e_select.py`, `e6_final.py`
- **Question:** does 4 DOF suffice, and what should the 4th motor be?
- **Method:** random base stop errors (dx, dy, dtheta) at 6 levels, 1,000 trials per level; success = both arms reach, pads/gripper aligned within friction/tolerance, motors within ratings, no tip.
- **Success rule:** >= 90% at +-3 cm / +-8 deg.
- **Results:**

| Layout | +-3 cm/8 deg | +-5 cm/12 deg | +-8 cm/20 deg | Arm kg |
| --- | --- | --- | --- | --- |
| Yaw-pitch-pitch-roll + pad | 100% | 100% | 91% | 0.40 |
| Yaw-pitch-pitch + pad | 92% | 65% | 34% | 0.33 |
| Yaw-pitch-pitch + gripper (top pinch) | 96% | 53% | 22% | 0.42 |
| Yaw-pitch-pitch-roll + gripper (5 DOF) | 99% | 63% | 35% | 0.49 |

- **Conclusion:** 4 DOF is enough if the 4th is a wrist roll and pads replace the gripper. Figure: `results/fig_e6_tolerance.png`.

## E2.3 Payload and tip-over - `e2_e5.py`, `e2_e5b.py`, `e7_mujoco.py`
- **Results:** total on base 2.2 kg (rating plan 4 kg). Worst-case tip limit (all objects, 1 cm margin) 1.65 kg; 0.9 kg without rear equipment; 1.95 kg with equipment at rear edge; 2.2 kg with 0.5 kg counterweight. Carry-pose tip: 2.90 kg calculated vs 2.8-2.9 kg in MuJoCo. Braking tip limit 6.2 m/s^2 (calc); in MuJoCo the object slips out at ~5 m/s^2 first.
- **Conclusion:** rating is not binding; grip (1.1 kg) then tip-over bind. Keep heavy equipment at the rear.

## E5.1 Placement - `e2_e5.py`, `e2_e5b.py`
- **Results:** elbow motor at joint: shoulder 0.795 N*m, arm 0.402 kg. Belt: 0.765 N*m, 0.462 kg. Linkage: 0.763 N*m, 0.458 kg. Wrist motor off the tip: 0.666 N*m (transmission mass not counted). No motor choice changes.
- **Success rule:** move a motor only if shoulder torque drops >= 15% AND it changes a motor choice or improves tip margin. **Not met.** Keep motors at joints.

## E7.2 MuJoCo full lift - `e7_mujoco.py`
- **Setup:** free base on 4 real contact points; servos position-controlled, torque-limited to continuous rating; yaw commanded 3 cm past contact to squeeze at its torque limit; mu 0.5; lift 8 cm; hold 3 s.
- **Results:** 0.5 kg box lifted 8.0 cm, slip 0.0 cm, base tilt 0.05 deg. Peak torques shoulder 0.80 (calc 0.80), elbow 0.31 (calc 0.35) N*m. Widths 6/14/18 cm and heights 5/15 cm all lifted. Mass sweep: holds 1.0 kg, drops 1.2 kg (calc 1.10). Narrow 6 cm box loads elbow to 0.82 of 0.98 N*m. Figure: `results/fig_e7_limits.png`.
- **Conclusion:** simulation confirms the hand calculations within ~10%; design works in physics simulation.

---

## E8: checks on the open items (`sim/e8_checks.py`, results/e8_checks.json)

**E8.1 Pad friction.** Question: does the design still hold if the pad friction is not 0.5? Method: analytic capacity (worst object, worst pad alignment, SF 1.5) and the MuJoCo lift of a 10 cm box (no SF) at friction 0.25, 0.3, 0.4, 0.5, 0.65, 0.8, masses 0.1 to 1.6 kg.

| Friction | 0.25 | 0.3 | 0.4 | 0.5 | 0.65 | 0.8 |
| --- | --- | --- | --- | --- | --- | --- |
| Calculated capacity, SF 1.5 (kg) | 0.10 | 0.25 | 0.40 | 0.50 | 0.70 | 0.75 (shoulder limit) |
| MuJoCo largest mass lifted (kg) | 0.5 | 0.6 | 0.8 | 1.0 | 1.3 | 1.6 or more |

Minimum friction to hold 0.5 kg with no margin: 0.34 (calculated). Published rubber on cardboard: 0.5 to 0.8. Conclusion: the design holds with its full safety factor across the published range. MuJoCo lifts about twice the calculated capacity because it tests one well-aligned box and has no safety factor.

**E8.2 Power.** Method: take each joint torque from the nominal MuJoCo lift (0.5 kg), convert to current with a straight line from Feetech's no-load current to stall current (STS3250 0.28 to 4.2 A at 4.9 N*m; STS3215 0.18 to 2.7 A at 2.94 N*m), sum all 8 servos. The upper number includes every servo's no-load current; the lower one leaves it out.

| Phase | Total current |
| --- | --- |
| Squeeze | up to 5.3 A |
| Lift | 4.4 to 6.3 A peak |
| Hold | 4.0 to 5.8 A |
| All 8 servos at rated torque | 10.2 A |

Each yaw motor draws about 1.5 A while squeezing. Conclusion: the Kobuki 12 V / 5 A port is too small with margin. Use a separate 12 V supply for the servos, or cap the yaw torque in the servo settings. The straight-line current model is an estimate; measure on hardware.

**E8.3 Equipment.** Real masses: Raspberry Pi 5 50 g, Jetson Orin Nano devkit 174 g, RPLIDAR C1 110 g, RealSense D435 72 g (+60 g mast, estimate), top plate 0.36 kg (estimate), driver and wiring 0.10 kg (estimate), laptop 1.8 kg (estimate). Results are in answers.md section 8. Pi layout: 0.75 kg, tip limit 1.40 kg, total 2.06 kg (51% of 4 kg). A laptop pushes the total to 95% of the budget.

**Base accuracy (literature, no experiment).** SLAM alone 6.9-22.5 cm (Thakur 2020); camera approach 2.0-8.7 cm and under 1 degree (Meng 2024); AprilTag about 1 cm close up (Abbas 2019). Combined with E6.1, a camera-guided final approach is required.
