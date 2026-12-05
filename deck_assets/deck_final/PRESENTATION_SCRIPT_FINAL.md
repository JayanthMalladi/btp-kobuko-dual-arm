# Presentation script: final deck (BTP_Academic_Deck_Larger_Visuals.html)

5 Dec 2026, 14:00 IST. About 7 min 15 s of speaking for 10 slides, which leaves 45 s of slack in an 8-minute slot.
SJM = Sree Jayanth Malladi, DVT = Dev Vrath Tewatia. The speaker split is a suggestion; swap as you like.
"SG §n" = section n of the study guide (study_guide.tex / PDF). Every number below matches the 5 Dec audit.
Hermes's old PRESENTATION_SCRIPT.md (4 Dec) is out of date: don't use it.

---

### Slide 1: Title (30 s) · SJM
"Good afternoon. We're Jayanth and Dev, guided by Dr. Atul Thakur. Our project is a design study of a two-armed robot on a Kobuki base. The goal is to open a bottle cap and pull a drawer while carrying half a kilogram, using only lab parts. The Kobuki is rated for 5 kg, and that number comes back throughout the talk."
- SG §1

### Slide 2: Research questions and findings (45 s) · SJM
"Since the midterm we ran 25 experiments on six research questions, and fixed the pass rule before each run. In short:
- Seven joints for a general workspace, six only for a task-specific layout.
- Both tasks run in Gazebo physics.
- The lab motors alone exceed the base rating. Moving them to the mast moves the centre of mass back but doesn't reduce the load.
- The base tips at rest.
- The printed shoulder gear falls short once print clearance is included.
- A hybrid spherical wrist covers both task orientations.

We excluded applied forces and artificial welds from every simulation, and every result was cross-checked independently."
- SG §1 (story table)

### Slide 3: RQ1, six or seven DOF (45 s) · DVT
"We scored a 9×9 grid of task positions (Eq. 2.1).
- For the bottle cap, the 6-DOF arm actually covered more: 40.74% against 35.80% for 7-DOF.
- For the drawer it reached only 80.95% of the 7-DOF region.
- The 6-DOF links also cut 42 to 52 mm into our own base and mast, and none of the 54 mast and shoulder geometries we tried passed.

So covering more is not passing. Six joints only works for a workspace laid out for it."
- SG §8. If asked "why does 6-DOF cover more but fail?": self-collision, which coordination cannot fix.

### Slide 4: RQ2, cap and drawer in Gazebo (50 s) · DVT
"Both tasks in DART physics.
- **Cap:** across three coordination modes the cap turned +415° to +419°, with bottle tilt at most 0.69°. That run used Gazebo's damping-only cap. With the 6 N hand the cap turned 323° of 360°, and the peak torque was 0.185 N·m against the 0.2 N·m a real cap needs.
- **Drawer:** it opened 113.7 of 117 mm. The grip delivers 9.9 to 12.3 N against 10 N of friction, so it stopped 3.3 mm short.

Cap torque is 2μFr (Eq. 2.2), and the pull is about 22 N at μ = 1.5."
- SG §9. Be honest: real joint friction locks the sim cap in DART, so we show motion and coordination, not a real cap breaking loose.

### Slide 5: RQ3, actuator choice and placement (55 s) · SJM
"Torque is g times the sum of mass times distance (Eq. 2.4).
- The arm alone needs 1.74 N·m at the shoulder; with 0.5 kg at 0.43 m that becomes 3.85 N·m.
- We design for twice that, 7.7 N·m.
- So the shoulder uses a NEMA 23 with a 30:1 printed cycloid. Our first sizing pass used 15:1, and the latest cycloidal design gives 30:1.
- The other joints use NEMA 17s: elbow 30:1, then 15, 15, 10 and direct drive.

Even so, the actuators alone weigh 6.94 kg, more than the 5 kg rating. Moving the shoulder and elbow motors to the mast moves the centre of mass back 9.2 mm, but the base still carries 11.55 kg. The gear mass is still uncertain while we choose the gear material."
- SG §2, §3, §4. If asked "15 or 30?": 30:1. 15:1 was the first EXP-D sizing pass.

### Slide 6: RQ4, base stability (45 s) · SJM
"The tip margin is the support edge minus the centre of mass (Eq. 2.11).
- With the motors on the mast, the centre of mass is at 179.7 mm, 29.7 mm beyond the 150 mm edge, so it tips at rest.
- Across 152 loaded poses the worst margins are −53, −33, −8 and −19 mm for the four layouts.
- A wider deck with casters gives +57.5 mm on paper, but a mobile base would need at least a 30 kg rating.

So the direction agreed with the M.Tech mentor is a stationary base."
- SG §7. This is a calculation: there is no usable tipping video, because the sim model weighed 20.3 kg.

### Slide 7: RQ5, printed cycloidal gear (55 s) · DVT
"A cycloidal drive rolls a 30-lobe disc inside 31 ring pins, so one motor turn moves the disc one lobe: 30:1 in a single flat stage. The weak point is where the plastic lobe presses on the steel pin. Hertz contact (Eq. 2.10) limits PLA to about 25 MPa.
- PLA, 2×8 mm discs: 4.52 N·m with a perfect fit, but with print clearance only about 2.5 of 16 pins touch, so it drops to about 1.1.
- ABS, 2×16 mm discs: 13.52 ideal, 3.16 with clearance.

Both fall short of 7.7 N·m once clearance is included. The next step is to bench-test the ABS stage."
- SG §5, §6. If asked "did you check the disc itself?": FEA of the disc body gives 1.6 MPa at 4.52 N·m, about 30× below yield, so the contact governs (deck_assets/fea/).

### Slide 8: RQ5, shoulder in Gazebo (40 s) · DVT
"We capped the shoulder torque at each gear's capacity with 0.5 kg in the hand.
- At 1.1 N·m it sagged 17°.
- At 4.5 N·m, the ideal-fit PLA value, it held, with little margin over the roughly 3.7 to 3.85 N·m needed.
- The 12 N·m run checks the controller, and 13.5 N·m also held.

These are torque limits imposed in simulation, so the printed stage still needs a physical bench test."
- SG §6 (Gazebo check)

### Slide 9: RQ6, spherical parallel wrist (45 s) · SJM
"The M.Tech mentor suggested a spherical parallel wrist to cut mass and energy. The published wrist only tilts about ±75°. The cap grip is inside that range, but the 90° side grip is outside. So we added one serial pitch joint. On paper the hybrid reaches both grips to within 0.05° and saves 270 to 290 g. On the full robot in Gazebo the cap tool aimed to 0.39°, but the side grip stalled near a singularity. We estimated the mass saving; energy is not yet measured."
- SG §10

### Slide 10: Conclusions (25 s) · SJM
"To sum up:
- **Ruled out:** NEMA 23 at every joint, the current 6-DOF layouts on this base, counterweight fixes, and the PLA 2×8 mm gear.
- **Kept:** 7-DOF or a task-specific 6-DOF, base-mounted belt drive, the ABS 2×16 mm gear after a bench test, a stationary base, and the hybrid wrist.

Our immediate next step is to bench-test one printed cycloidal stage. Thank you."

---

## Backup slides (Q&A only)
- **B1, cycloid profile and contact:** 30 lobes, 31 pins, 1.1 mm eccentricity, 25 MPa allowable. SG §5–6.
- **B2, belt drive:** 169 N at 3.41 N·m (F = τ/r_p, pulley radius about 20 mm). EXP-K was planned, not run. SG §10.
- **B3, grip force:** about 22 N at μ = 1.5 (2 × 1.5 × (6 + 1.5) = 22.5). SG §9.
- **B4, wrist reach:** ±75° cone; the 90° side grip is outside it. SG §10.
- **B5, evidence checks:** applied-force passes were rejected, the cap-angle formula was fixed, Hertz traced the gear limit to the PLA lobe, and the belt readings came from an unsettled arm.

## Do not say
333 g · 11.71 kg · 3.74 N·m · 27 N·m (as a requirement) · 82.7 MPa · 419.6/88.3 MPa · 5.39/23.68 N·m · 0.12–0.43 kg · 91 °C · "metal pins" · "10 days"

For likely panel questions, see SG §12.
