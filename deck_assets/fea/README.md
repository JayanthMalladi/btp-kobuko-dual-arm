# Gear FEA results (copied from Hermes results/exp-n/fea, 2–3 Dec 2026)

Current design: EXP-O b_4p_PLA (30:1, 30 lobes / 31 pins, 2 x 8 mm PLA discs, 4 x 6 mm steel output pins).
All solves are 2D plane-stress (numpy/scipy), ANALYTIC: no CalculiX/FreeCAD/SolidWorks run exists.

| File | What | Load | Max | Design |
|---|---|---|---|---|
| fine_fea_4pin.png/.json | EXP-Q disc web, real lobe outline + 4 holes, PLA E 3.5 GPa, 16.8k nodes | 4.52 N·m (ring-Hertz limit) | 1.57 MPa von Mises | CURRENT |
| fine_fea_3pin.png/.json | same, 3-pin variant | 4.52 N·m | 1.07 MPa | 3-pin variant of current |
| pin_fem_result.json | EXP-Q output-pin beam (6 mm, 24 mm span) | 4.52 N·m | 8.9 MPa bend (4-pin); steel deflection 5.5 µm | CURRENT |
| coarse_fea.png/.json | EXP-N/P coarse disc body (lobe simplified to a circle plate), PLA E 2.9 GPa, 8k nodes | 5.0 N·m | 7.19 MPa | current size, simplified geometry |

Reading: the PLA disc body is ~30x below yield; it is not the weak point. The limit is lobe/ring-pin Hertz contact (25 MPa allowable -> 4.52 N·m ideal, ~1.1 N·m with print gaps).

Reports: EXP-Q_report.md (fine FEM, 3 Dec 02:07) and EXP-P_report.md (3D model + coarse FEA, 3 Dec 00:23), copied verbatim.
Caution: EXP-P quotes 82.7 MPa / 419.6 vs 88.3 MPa and 91 °C, and EXP-Q says pins "must be metal". These were superseded by the 4 Dec gear review (the fatigue figure is a tool artefact, the pins were already steel, and the temperature was computed at 1000 rpm). Do not quote them.
EXP-N in the folder name is only where Hermes saved the files: all of it is gear FEA, not wrist FEA.
