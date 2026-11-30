# Answers to the guide's questions (first full design loop, simulation only)

Date: 2026-09-30. No hardware was used. Every number comes from a datasheet, a calculation, or a simulation. The code is in `sim/`, and raw results are in `sim/results/`. Items marked *estimate* are engineering guesses that still need checking.

## Recommended design in one table

| Item | Value | Backing |
| --- | --- | --- |
| Joints per arm (4 motors) | Base yaw, shoulder pitch, elbow pitch, **wrist roll**, plus a passive rubber pad (no gripper) | E6.1 tolerance study, E7 MuJoCo lift |
| Grasp | Both arms squeeze the object's left and right faces; the yaw motors provide the squeeze | E3/E7 |
| Link lengths | L1 (shoulder to elbow) = 0.12 m, L2 (elbow to pad) = 0.14 m | E3.1 sweep + E6.1 |
| Shoulder mounting | 10 cm ahead of the base centre, 12 cm apart (y = +-6 cm), 17.5 cm above the floor | E3.1 sweep |
| Motors | Yaw: Feetech STS3250 (74.5 g, rated 1.57 N*m). Shoulder: STS3250. Elbow: STS3215 (55 g, rated 0.98 N*m). Wrist roll: STS3215 | E4 loop + datasheets |
| Arm mass | 0.40 kg each; motors are 0.26 kg of that (65%) | E4 |
| Design object | up to 0.5 kg, boxes 6 to 18 cm wide and 5 to 15 cm tall, on the floor | Chosen default |
| Motor placement | All motors at their joints | E5 |
| Link material | 20x20x1.5 mm aluminium square tube (0.30 kg/m) | Calculation (deflection) |

## 1. Literature review
32 sources are listed in `literature.md`, with an extraction table of 16 robots and a short synthesis. The main points:
- Arms on a Kobuki-class base (LoCoBot) carry 50 to 250 g each. Payloads over 1 kg need bases of 23 kg or more (Stretch, HSR, TIAGo).
- Toyota's HSR picks objects off the floor with a 4-DOF arm by moving its base, which supports our 4-motor answer.
- Holding a box between two friction pads is a published grasp (1.7 to 2.2 kg boxes with pads of friction 0.4).
- Moving motors to the shoulder (LIMS, Barrett WAM) pays off on big, fast arms; small servo arms keep motors at the joints.

## 2. Base safety rating -> payload
- **Rating:** the Kobuki's rated payload is 5 kg on a hard floor and 4 kg on carpet (Kobuki specs). Planning to 80% gives **4 kg**.
- **Our total:** 2 arms (0.80 kg) + equipment (0.75 kg from real parts: Raspberry Pi 5, RPLIDAR C1, RealSense D435 on a short mast, top plate, wiring; see E8.3) + object (0.5 kg) = **2.06 kg**. That is 51% of the planned 4 kg, so **the rating is not what limits us**. A laptop instead of a Pi raises this to 3.8 kg (95%), so use an on-board computer, not a laptop.
- **What does limit us:**
  1. **Grip:** the pads slip at about **1.1 kg** (calculated). MuJoCo agrees: it holds 1.0 kg and drops 1.2 kg.
  2. **Tipping forward:** the Kobuki's contact points (wheels at y = +-11.5 cm, casters at x = +11.5 / -13.5 cm, from its URDF) make a small diamond. The front caster is only 11.5 cm ahead of the centre.
     - In the carry pose, the calculated tip-over mass is **2.90 kg**. MuJoCo tips between 2.8 and 2.9 kg, which agrees within 4%.
     - Across all test objects, with a 1 cm safety margin, the limit is **1.65 kg** with the 0.9 kg equipment guess, and **1.40 kg** with the real-parts layout (section 8).
- **Where equipment sits matters.** The 0.9 kg of equipment near the rear works as a counterweight. Removing it drops the tip limit from 1.65 to 0.9 kg; moving it to the rear edge raises it to 1.95 kg. Put the battery and computer at the back.
- **Braking while carrying:** the calculated tip limit is 6.2 m/s² of braking. In MuJoCo the object slips out of the pads before the base tips, at about 5 m/s². Keep braking below about 4 m/s² while carrying.
- **Decision:** design for a 0.5 kg object. That leaves a safety factor of 2.2 on grip and 2.8 on the worst-case tip-over. Going heavier needs a 2:1 belt on the yaw joint (0.75 kg) or a bigger motor class (1 kg).

## 3. Link dimensions, reach, safe weight
- A sweep of 2,500 geometries per grasp style (`fig_e3_linkmap.png`) shows that many length combinations work.
  - The lightest feasible arms have **L1 + L2 of about 0.26 m** with shoulders at the front of the base.
  - Arms shorter than 0.24 m in total cannot reach past the bumper down to the floor.
  - Every total length from 0.24 to 0.52 m has at least one working layout. Longer arms are heavier and eat into the tip-over margin.
- The chosen L1 = 0.12 m and L2 = 0.14 m keep the elbow torque low (0.35 N*m) and pass the tolerance test.
- **Stiffness:** an aluminium tube bends about 0.07 mm under a 5 N tip load (calculated). The same section in PLA plastic bends about 1.3 mm. Aluminium is preferred; printed PLA is acceptable only for the pad and brackets.
- **Safe arm weight:** 0.40 kg per arm. At 0.5 kg object the static tip margin is 4.4 cm.

## 4. Motors and their weight
- **The surprise:** the biggest load is not the shoulder lifting; it is the **yaw joint squeezing** the object.
  - Holding 0.5 kg by friction (assumed pad friction coefficient 0.5, safety factor 1.5) needs about 10 N of pad force.
  - At a 0.15 m lever that is **1.48 N*m continuous on the yaw motor**, against 0.80 N*m on the shoulder and 0.35 N*m on the elbow.
- **Selection rule:** the lightest motor whose continuous rating covers the load x 1.5.
  - Continuous rating = Feetech datasheet "rated torque", or 20% of stall for Dynamixel (ROBOTIS guidance).
  - The loop converged in 2 iterations.
- **Comparison:** Dynamixel XM430/XM540 would work but are heavier or cost more for the same continuous torque. Hobby MG996R servos give no position feedback and too little continuous torque.
- **Weight:** motors are 65% of each arm's mass, so the motor choice drives arm mass.

## 5. Actuators at the shoulder or at the joints
- **Moving the elbow motor to the shoulder** (belt or parallelogram linkage) cuts shoulder torque by only 4% (0.795 to 0.765 N*m). It adds about 60 g per arm and changes no motor choice. It fails the 15% rule set in the plan.
- **Moving the wrist-roll motor** off the tip would cut shoulder torque by 16%. It needs a cable or shaft through two moving joints, and it still changes no motor choice.
- **Decision:** keep **all motors at their joints**. A transmission is worth more as a 2:1 gear-down on the yaw joint if heavier objects are ever needed.

## 6. Is 4 DOF enough?
**Yes, but the 4th motor should be a wrist roll, not a gripper.**
- Because both arms squeeze one object, pads do the gripping, and a gripper motor adds nothing.
- A 4-motor arm with yaw, pitch, pitch and wrist roll lines the pad up with the object's face even when the base stops crooked.
- **Tolerance to base stopping error** (1,000 random trials per level, `fig_e6_tolerance.png`):

| Layout | +-3 cm / +-8 deg | +-5 cm / +-12 deg | +-8 cm / +-20 deg | Arm mass |
| --- | --- | --- | --- | --- |
| 4 DOF: 3 joints + wrist roll + pad (recommended) | 100% | 100% | 91% | 0.40 kg |
| 4 DOF: 3 joints + pad (gripper unused) | 92% | 65% | 34% | 0.33 kg |
| 4 DOF: 3 joints + gripper (top pinch) | 96% | 53% | 22% | 0.42 kg |
| 5 DOF: 3 joints + wrist roll + gripper | 99% | 63% | 35% | 0.49 kg |

- **Requirement this puts on SLAM and navigation:** the base must stop within about +-5 cm and +-12 degrees of the planned grasp spot. Nav2's default goal tolerance is 0.25 m and 0.25 rad (about 14 degrees), which is too loose. Plan a slow final approach using the camera.

## 7. MuJoCo check of the whole design (E7.2)
- The base rests freely on its four real contact points, and the servos are limited to their datasheet continuous torque.
- Lifted a 0.5 kg box 8 cm with no slip. Also lifted boxes 6, 14 and 18 cm wide and 5 and 15 cm tall.
- Peak torques matched the hand calculation: shoulder 0.80 vs 0.80 N*m, elbow 0.31 vs 0.35 N*m.
- The narrowest box (6 cm) loads the elbow to 0.82 of its 0.98 N*m rating, which is the tightest case.

## 8. Checks on the open items (E8, `sim/e8_checks.py`)
- **Pad friction.** Published rubber-on-cardboard friction is 0.5 to 0.8 (Engineering ToolBox), so the assumed 0.5 is the low end.
  - Calculated capacity with the 1.5 safety factor: 0.25 kg at friction 0.3, 0.5 kg at 0.5, 0.7 kg at 0.65.
  - Without any safety factor, holding 0.5 kg needs friction of at least 0.34 (calculated, worst object and alignment).
  - MuJoCo (10 cm box, no safety factor) lifts 0.5 kg at friction 0.25, 1.0 kg at 0.5 and 1.6 kg at 0.8.
  - **Verdict:** the design holds with a 1.5 safety factor across the published range. Confirm with the tilt test once pads exist.
- **Power.** Current estimated from MuJoCo joint torques and Feetech's no-load and stall currents (assumes current rises in a straight line with torque):
  - Holding the 0.5 kg box: 4.0 to 5.8 A for all 8 servos. Lifting peaks at 4.4 to 6.3 A. The lower number leaves out the servos' no-load current.
  - The two yaw motors squeezing draw about 1.5 A each, the largest share.
  - **Verdict:** the Kobuki's 12 V / 5 A arm port is **not enough** with margin. Power the servos from their own 12 V supply (a separate 3S battery at the rear, which also helps against tipping), or cap the yaw torque in the servo settings to what the grip needs. Measure the real current in the first hardware test.
- **Equipment from real parts** (E8.3; tip limit uses the worst object, 1 cm margin):

| Equipment layout | Mass | Tip-over limit | Total on base | Braking limit |
| --- | --- | --- | --- | --- |
| Pi 5 + lidar + camera | 0.75 kg | 1.40 kg | 2.06 kg (51%) | 5.4 m/s² |
| Jetson Orin Nano + lidar + camera | 0.88 kg | 1.50 kg | 2.18 kg (55%) | 5.6 m/s² |
| Laptop on the plate centre | 2.50 kg | 2.30 kg | 3.81 kg (95%) | 5.9 m/s² |
| Laptop at the rear edge | 2.50 kg | 3.10 kg | 3.81 kg (95%) | 7.8 m/s² |

  The camera on a front mast moves the centre of mass forward, so the realistic tip limit (1.40 kg) is a little below the design-loop-1 estimate (1.65 kg). It is still 2.8 times the 0.5 kg design object.
- **Base stopping accuracy.** The grasp needs the base within ±5 cm and ±12° (100% success) or ±8 cm and ±20° (91%).
  - SLAM alone: 6.9 to 22.5 cm average error on a TurtleBot3 (Thakur et al. 2020). Not good enough on its own.
  - Nav2's default goal tolerance: 0.25 m and 0.25 rad. Too loose; tighten it.
  - Camera-based approach to an object: 2.0 to 8.7 cm and under 1° in a real kitchen (Meng et al. 2024).
  - AprilTag markers: about 1 cm mean error at close range, up to 4.4 cm at 70 cm (Abbas et al. 2019).
  - **Verdict:** navigate with SLAM to about 50 cm from the object, then finish with a slow camera-guided approach. That lands inside the 91 to 100% region.

## Remaining assumptions (need hardware or the guide)
- Guide's OK to use the 4th motor as a wrist roll instead of a gripper.
- Real pad friction (tilt test) and real servo current (first power-on test).
- Estimated masses: top plate 0.36 kg, wiring and driver 0.10 kg, camera mast 60 g, brackets 15 g, pad 20 g.
- Model simplifications: the Kobuki's spring-loaded wheels are modelled as rigid, and its centre of mass is assumed at the geometric centre. Motor speeds were not checked (the lifts are slow).
