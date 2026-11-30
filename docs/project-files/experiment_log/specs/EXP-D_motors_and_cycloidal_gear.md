# EXP-D: Motor sizing (NEMA23 shoulder, NEMA17 + printed cycloidal elsewhere) and cycloidal gear design + SolidWorks model

Owner: Hermes on Jayanth's PC, same architecture. Spec by the coordinator, 2026-11-25, from Jayanth's answer 7:
"A, but the cycloidal gear, we have to also model it in SolidWorks." Can run in parallel with EXP-C (offline only).
Branch exp-d-motors-gear from exp-b-6dof-tasks. Do not push. Do not touch D:\prime-agent-harness.

## Constraints
No spending: lab parts only. Lab has Accu NEMA23-56-3-1.8. NEMA17 + cycloidal reduction is the starting point.
Bearings 3D-printed for the prototype. Industry-standard parts where unknown. PLA and ABS available.
Payload 500 g. Simulate and analyse before printing.

## Assumptions (state in the write-up; Jayanth to confirm from the motor label / datasheet)
- NEMA23-56 (56 mm body): holding torque ~1.2 N m, mass ~0.7 kg (typical; find the Accu datasheet if online, else keep).
- NEMA17 (48 mm body): holding torque ~0.45 N m, mass ~0.36 kg. Usable torque = 50% of holding torque at working speed.
- Steppers driven by standard drivers (e.g. TB6600/DRV8825-class), microstepping; note driver count needed.

## Steps
1. Torque table: per joint (j0 yaw, j1 pitch, j2 elbow, j3-j5 wrist; j2b locked) peak and RMS torque from EXP-B
   torque tables (W1, W2) plus 500 g payload, plus a static worst case (arm stretched horizontally). Safety factor 1.5.
   Update with EXP-C torques when they land (mark which source).
2. Motor assignment: NEMA23 at the joint with the highest torque (expected shoulder pitch j1), NEMA17 + cycloidal at the
   others. For each joint: required output torque, chosen ratio, motor torque margin, output speed, mass. If a joint
   needs no reduction, say so. Mass budget of all actuators per arm and for two arms vs the Kobuki payload limit.
3. Cycloidal gear design (parametric Python): ratio candidates 10:1-30:1 (one less lobe than pins), pin circle radius,
   pin dia, eccentricity, disc thickness, output pins, bearing sizes, for PLA and ABS. Generate the exact disc profile
   (epitrochoid with pin-radius offset) and check for undercut/cusps.
4. Weakest point: analytical (Hertzian contact on lobe/pin, pin bending/shear, output-pin holes, eccentric bearing
   load, printed-bearing load) AND a 2D/3D FEA of the disc (e.g. CalculiX or scikit-fem with a meshed profile) at the
   required output torque x 1.5. Material data for PLA/ABS (yield, modulus) with sources; include layer-direction
   derating. Report the weakest element, its safety factor, and what to change if < 1.5.
5. SolidWorks handoff (Jayanth's team builds the model in SolidWorks): produce (a) DXF of the disc profile and pin
   layout at final dimensions; (b) a parameter table (CSV) usable as a SolidWorks design table / global variables;
   (c) the equation-driven-curve equations in SolidWorks syntax (parametric x(t), y(t)); (d) a STEP of each part
   (disc, pin housing, input eccentric, output flange) via CadQuery so they can import and check; (e) a step-by-step
   SolidWorks build guide in plain language (sketch, extrude, pattern, mates). Check the STEP opens (re-import in
   CadQuery/FreeCAD) and that the DXF profile matches the Python profile within 0.01 mm.
6. Write-up: torque table, motor assignment, gear dimensions per joint, weakest point + safety factors, mass budget,
   print settings suggestion (infill, orientation), files list. Append EXPERIMENT_LOG entry.

## Checks (lead writes before delegating)
- Torque table rows trace to a CSV source; safety factor applied consistently.
- Gear profile: no self-intersection, min lobe radius > pin radius; DXF/STEP round-trip within 0.01 mm.
- FEA mesh-convergence check (two mesh sizes within 10%).

## Outputs
results/exp-d/ (torque_table.csv, motor_assignment.md, gear/*.dxf, *.step, design_table.csv,
solidworks_guide.md, fea/, step<N>.md), results/<date>-exp-d-summary.md.
