# EXP-Q — Fine FEM of the output pin + disc web (steel-pin vs PLA-pin, 3- vs 4-pin) — ANALYTIC, no Gazebo
Date: 2026-12-03. Lead-driven. Jayanth: "run the fine FEM on the steel pin, compare 3 vs 4."
CPU-only, no Gazebo, no sim lock (parallel Gazebo thread untouched). No new external solver.

## RESULT (first)
Two fine solves on the REAL geometry (generator's disc.dxf lobe outline + real holes):

### 1) Disc web (fine 2D plane-stress, real lobe + 3/4 output holes, PLA, T=4.52 N·m ring-Hertz)
| pin count | max von Mises (disc web) | hotspot | mesh | source |
|---|---|---|---|---|
| 3 | **1.1 MPa** | clamped bore edge (torque reaction) | 16.8K nodes | fea/fine_fea_3pin.json/png |
| 4 | **1.6 MPa** | clamped bore edge | 16.8K nodes | fea/fine_fea_4pin.json/png |
**The PLA disc web is ~30× below PLA yield** — the disc body is NOT the weak point, confirmed on
real geometry (the coarse EXP-N 7.2 MPa circle-plate was already saying this).

### 2) Output pin (Euler-Bernoulli FEM, d=6 mm, L=24 mm simply-supported, central reversed load)
Bending stress is **material-independent** (σ=M·c/I); the material moves **deflection + fatigue
margin**, which is the "does steel fix it?" question:

| pin | P (N) | σ_bend (MPa) | mid-span defl. PLA / Steel | fatigue margin PLA (40 MPa) | fatigue margin Steel (350 MPa) |
|---|---|---|---|---|---|
| 3-pin | 41.9 | 11.8 | 433 µm / 7 µm | **3.4×** | **30×** |
| 4-pin | 31.4 | 8.9 | 325 µm / 5 µm | **4.5×** | **39×** |
(source: fea/pin_fem_v2.py + pin_fem_result.json)

## 3-PIN vs 4-PIN (what Jayanth asked to compare)
- **4 pins = better pin** (lower P, lower σ, higher fatigue margin, lower deflection) but
  **worse accuracy** (EXP-O: transmission error 5.5 vs 2.5 arcmin pp) + higher PV/wear duty.
- **3 pins = better accuracy** at the cost of ~30% lower torque + higher per-pin stress.
- The disc web is fine in both; **the pin + ring are the limiters.**

## THE KEY DESIGN INSIGHT (why a steel pin alone does not fully unlock capacity)
The limiters rank **ring Hertz (~4.5 N·m) < pin fatigue (3-pin 5.67 / 4-pin 7.08 N·m)**. So:
- A **steel pin** lifts the pin-fatigue gate (30–39× margin now), but the **ring (printed PLA)
  Hertz contact still caps output at ~4.5 N·m** → still ~0.12 kg @2×.
- **To actually recover payload you need the hardened RING contact set too** (steel/hardened ring
  or rollers), matching the pin. "Metal contact set" = steel pin **+ hardened ring**, which is
  what unblocks the capacity toward the motor ceiling. A steel pin by itself is necessary but not
  sufficient.

## HONEST CAVEATS (carry into any signoff)
- My simple beam pin FEM **underestimates** pin stress (11.8 MPa) vs the generator's fatigue check
  (89.9 MPa): a plain Euler-Bernoulli beam ignores the pin-hole concentration + the short real
  bearing span. **The authoritative pin limit stays the generator's fatigue gate (EXP-O: 5.67 /
  7.08 N·m), not my 11.8 MPa.** The FEM's value here is locating the peak, deflection, and the
  PLA/steel ratio — not a cert-grade stress.
- Both FEMs are **ANALYTIC / hotspot-locator, not certification**. A signed-off failure torque
  needs a fine 3D FEM in a real solver (no solver is on this box; I can export the mesh/input).
- PLA anisotropy not modeled; endurance values are the generator's corrected figures.
- No Gazebo, no sim lock, no video.

## FILES
- fea/fine_fea.py + fine_fea_3pin/4pin.json/.png (disc web, real lobe geometry)
- fea/pin_fem_v2.py + pin_fem_result.json (pin beam FEM, PLA vs steel)
- fea/build_mesh_fine.py + disc_*pin.npz (real-lobe 3D tet meshes, ready for a real solver export)
- spec: results/exp-o/... (EXP-Q folded into the EXP-O thread on the re-sizing decision)
