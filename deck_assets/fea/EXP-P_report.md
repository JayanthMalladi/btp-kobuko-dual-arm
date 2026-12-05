# EXP-P Report — 3D cycloidal-reducer assembly + coarse FEA weak-point (ANALYTIC; no Gazebo)
Date: 2026-12-02 (IST). CPU-only; ran side-by-side with Jayanth's parallel Gazebo thread
(no sim lock, no Gazebo boot).

## RESULT (first, as requested)
1. **The 3D model WORKS.** `results/exp-n/cad/` and `results/exp-n/cad_3pin/` each hold a
   full-assembly **BREP STEP (3.7 MB, OCCT kernel -> SolidWorks-importable)** + 11 per-part
   STEP/STL, **all STL watertight** (verified trimesh is_watertight=True), plus a BOM, DXF,
   and an animated motion GIF. These are the "3D SolidWorks module" deliverables.
2. **Weakest point = the OUTPUT PIN (output pin/hole contact), NOT the disc body, NOT the
   teeth.** Two independent sources agree:
   - **Generator Hertz + fatigue checks (authoritative):** at our spec (3 output pins, 27 N·m,
     PLA disc) the drive BLOCKS its own export. Hertz contact at the output pin = 82.71 vs a
     25 limit; the ring contact is "good for ~4.5 N·m out"; and the **fully-reversed fatigue
     stress at the output pin is 419.6 MPa vs a corrected fatigue strength of 88.3 MPa**
     ("a crack after ~167 h, not a part that holds").
   - **My coarse 2D FEA of the disc BODY (corroboration):** max von Mises = **7.2 MPa**
     (node at the edge of output hole #2), i.e. the disc body is nowhere near its limit.
     Conclusion: the disc plate is fine; **the pin hole / pin contact is the weak point.**
3. **Headline: a printed 3-pin PLA cycloidal disc is good for ~5 N·m, NOT the 27 N·m the
   sizing study assumed.** The 3-pin design passes the generator's own checks at 5 N·m and
   blocks above it (fatigue).

## WEAK-POINT ANALYSIS (the answer to "find the weakest point on the cycloidal gear")
| element | stress / limit | verdict @ 27 N·m | source |
|---|---|---|---|
| **Output pin (Hertz contact)** | 82.71 vs 25 (limit) | **FAIL — governs** | src/expN_27nm_3pin_checks.log |
| **Output pin (fully-reversed fatigue)** | 419.6 vs 88.3 MPa | **FAIL — crack ~167 h** | src/expN_27nm_3pin_checks.log |
| **Ring / ring-pin contact (Hertz)** | "good for ~4.5 N·m out" | FAIL above ~4.5 N·m | src/expN_27nm_3pin_checks.log |
| **Load concentration** | ~4/16 pins carry; peak 2.8× ideal -> derates to ~1.62 N·m | FAIL | same |
| **PLA on-steel wear (PV)** | ring + output pin past wear limit -> "wears round before it breaks" | FAIL | same |
| **PLA overtemp** | 91 °C in still air vs 55 °C PLA limit | FAIL | same |
| **Disc BODY (my coarse FEA)** | max 7.2 MPa (at hole #2 edge) vs PLA ~50 MPa yield | **PASS (body is not weak)** | fea/coarse_fea_result.json |

**Reading:** the *body* of the printed gear is strong; the failure is at the **output pin /
hole contact** — contact pressure, fully-reversed fatigue, wear, and heat. That is where to
reinforce (thicken the pin section, use a harder/metal pin, add pins, or lower the load).

## PIN-COUNT SWEEP (Jayanth: "sweep 2/3/4, report which is strongest per N·m") — ~24:15
| N pins | max passing torque (0 check errors) | governing just above | transmission error pp |
|---|---|---|---|
| 2 | **INVALID** (generator enforces >=3; 2-pin wheel is under-constrained) | — | — |
| 3 | **5.68 N·m** | FATIGUE_LIFE (90.1 vs 88.3 MPa fully-reversed) | 2.48 arcmin |
| 4 | **7.09 N·m** (+25%) | FATIGUE_LIFE (90.0 vs 88.3 MPa) | 5.52 arcmin |

**Strongest per N·m: 4 pins, at the cost of accuracy (2.5 -> 5.5 arcmin) and higher PV/wear duty.
3 pins = better accuracy.** Note: the Hertz ring limit caps usable torque at ~4.5 N·m regardless
of pin count — the ring, not the output pins, is the Hertz-governed ceiling; pin count moves the
FATIGUE gate, not the Hertz one. Source: src/pin_sweep_results.json (corrected).

## 3D SCREENSHOTS (rendered from the actual STLs, matplotlib 3D)
- docs/shot_wheel_iso.png / shot_wheel_top.png — the cycloidal wheel: toothed rim, center bore,
  3 pin holes. shot_wheel_top shows the teeth + holes from above.
- docs/shot_assembly_exploded.png — 8-layer exploded assembly (housing, input plate, disc_1,
  disc_2, ring pins, eccentric shaft, output plate, output flange).
- cad_3pin/motion.gif — the generator's own animated kinematic view (input driving slow output).

## CROSS-CHECK on the EXP-M / EXP-M(b) sizing (important)
The sizing study's PLA ceiling was a **crude bulk-shear** figure (~36.75 N·m). This gear
analysis shows the real printed cycloidal limiter is **contact + fatigue, ~4.5 N·m** — i.e.
**the bulk-shear ceiling OVERPREDICTS what a printed cycloidal disc actually delivers by
~8×.** A proper re-sizing to a **Hertz/fatigue-governed** model is the follow-up experiment
(not auto-run; it changes the certified 30:1 result). The 30:1 "2.79 kg @2.0×" claim rests on
the bulk-shear ceiling, which this analysis says is not the true printed-gear limit.

## WHAT EACH DELIVERABLE IS
- `results/exp-n/cad/` — **generic passing 30:1 model** (5 N·m, 6 output pins, PLA disc,
  steel pins): clean importable assembly + parts + BOM + report.
- `results/exp-n/cad_3pin/` — **our 3-pin assumption model** (5 N·m, passes): importable
  assembly + parts + BOM + report. This is the "3-pin" one Jayanth asked to have.
- `results/exp-n/fea/` — `coarse_fea_v2.py` (the FEM), `coarse_fea_result.json`,
  `coarse_fea.png` (the stress image; hotspot at hole #2 edge).
- `results/exp-n/src/expN_27nm_3pin_checks.log` — the 27 N·m / 3-pin failure checks (the
  weak-point evidence). `design_expN.json` / `design_expN_3pin_5nm.json` = the design inputs.
- `results/exp-n/docs/EXP-P_spec.md` — every assumption (3-pin, teeth, material, load,
  coarse FEM, no Gazebo).

## ASSUMPTIONS STATED (per Jayanth's requirement)
- **3 output (planet) pins at 120°** — *stated assumption* (common for a ~35 mm wheel);
  flipping to 2/4/6 regenerates. Load/pin = T/(N·r).
- **Tooth form = the generator's exact cycloidal conjugate** (imported, not hand-built).
- **Material PLA (E 2900 MPa, FDM mid-range)** primary; ABS alternative.
- **Load static 27 N·m** (the EXP-M motor-limited output) for the weak-point check; the
  passing model is generated at 5 N·m.
- **FEA is COARSE 2D plane-stress** (lobe simplified to a circular plate) -> ANALYTIC
  hotspot locator, NOT certification-grade.
- **No Gazebo, no sim lock** — fully independent of the parallel thread.

## HONESTY / CAVEATS
- The generator stamps "preliminary sizing, not a certification; validate a prototype."
  I carried that forward. The weak-point is a strong engineering indication, not a proof.
- The 35 mm "pitch" from the sizing study does not map cleanly onto a 30-lobe cycloidal
  (which wants a ~115 mm disc for printable lobe pitch) — I documented that and used the
  generator's real geometry rather than force a non-printable 35 mm.
- The FEA disc-body value (7.2 MPa) is a coarse locator; a fine 3D FEM of the *pin* would
  give the certification-grade number. I can export a fine-mesh input if requested.
- Final "it opened in *your* SolidWorks" is the one check only Jayanth can do (no SW CAD
  on this box); I can only prove the STEP is a valid closed solid (it is — BREP + watertight STLs).

## PROVENANCE
- Generator: `medinstech/cycloidgen` 8.0.0 (Apache-2.0). Output files: assembly.step,
  step/*.step, stl/*.stl, bom.csv, report.{json,pdf}, motion.gif, NOTICE.txt.
- FEA: custom `fea/coarse_fea_v2.py` (numpy/scipy/matplotlib in the exp-n venv).
## FINE FEM FOLLOW-UP (queued per Jayanth: "keep coarse, queue the fine FEM")
- Queued, NOT run: a fine 3D FEM of the OUTPUT PIN (CalculiX input) for a signed-off
  failure-torque number. Trigger to run it: Jayanth says go. It is the gate for the
  pin-material decision (metal pin vs printed pin) he deferred to "after fine FEA".
- Where it will live: results/exp-n/fea/fine/ (mesh + CalculiX .inp + results).

