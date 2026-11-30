# EXP-D2: Cycloidal gear correction

Owner: Hermes on Jayanth's PC, btp profile. From Jayanth (typed 2026-11-27 06:53 IST): "fix the gear".
Branch exp-d2-gear-fix from exp-d. Do not push. Do NOT touch D:\prime-agent-harness. Runs alongside EXP-S at low
priority (max 2 workers; EXP-S keeps priority on workers and the sim).

## Problem (found by the EXP-S step 0 audit)
expd/cycloidal_gear.py: the disc profile uses the wrong parameter (phi = pi*t), so the outline does not close and
self-intersects; eccentricity e is about half the pin-circle radius for every joint (j0/j3 e=10 on R=18 mm,
j1/j2 12 on 22, j4 9 on 16). Real drives of this size use about 1-2 mm. Everything derived from the geometry is suspect.
The motor choices (torque, ratio, mass) do not depend on the disc shape and stay, unless the corrected gear mass changes.

## Steps
1. Correct the profile with the standard cycloid-disc equations (cite the source), pins = lobes + 1 for single
   stage. Per joint, pick R (pin circle), pin radius, e and N so that: profile closed and not self-intersecting,
   no undercut (min radius of curvature of the disc > pin radius), e realistic (state the rule used, e.g.
   e/R and the K1 = e*N_pins/R shortening coefficient within published limits), fits the NEMA17/NEMA23 envelope.
   Ratios per EXP-D (j0 15:1, j1 15:1, j2 30:1, j3 15:1, j4 10:1). For 30:1 say whether it is single or two-stage.
2. Regenerate: DXF, STEP (disc, pin housing, eccentric, output flange), variant-B back plates and pin holes,
   design_table.csv, solidworks_equations.md, SolidWorks macro inputs. Old files moved to a SUPERSEDED folder.
3. Re-run the disc FEA and the pin stress for both pin variants (steel; printed, supported both ends). Table old vs new.
   Recompute gear mass; say whether the 6.94 kg actuator total or any motor choice changes.
4. Video evidence (standing rule): a physics sim of the j1 drive in MuJoCo (STEP solids -> meshes/SDF contact,
   motor torque on the input, measure the output). Pass: measured ratio within 2% of 15:1, no jamming over 3 output
   turns, no interpenetration > 0.1 mm. If MuJoCo contact on the non-convex disc cannot be made to work, say so
   plainly, and fall back to a 3D render of the real STEP solids moving with the exact kinematics plus a per-frame
   interference-volume check (must be 0), labelled "kinematic + interference check, not physics".
   Fixed camera, parts clearly visible and lit, 1280x720, caption with ratio and PASS/FAIL. Plus an FEA contour image.

## Checks (lead writes first)
- Profile: closed, valid polygon (shapely is_valid), no self-intersection, min curvature radius > pin radius.
- Every STEP/DXF re-imports; dimensions in design_table.csv match the STEP.
- Video checks per EXP-S step 5 (no frame jumps, caption numbers = log), and a 12-frame contact sheet that the
  RC coordinator session reviews before anything reaches Jayanth.

## Outputs
results/exp-d2/: corrected parts, tables, FEA, video, contact sheet, summary, EXPERIMENT_LOG entry.
