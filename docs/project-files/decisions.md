# Decision log

Each decision: what was decided, the backing (calculation / paper / experiment), evidence, status.
Status values: Open, Hypothesis, Decided, Revisited. Summary of all answers: [answers.md](answers.md).

| # | Decision | Current value | Backing | Evidence | Status | Updated |
| --- | --- | --- | --- | --- | --- | --- |
| D0 | SLAM approach | Rebuild fresh (not recover) | User decision | scope.md | Decided | 2026-09-30 |
| D1 | Payload | Design object 0.5 kg; total on base 2.06 kg vs 4 kg planned (80% of 5 kg rating). Limits: grip 1.1 kg, tip-over 1.40 kg worst case with real equipment | Datasheet + calculation + MuJoCo | E2.3, E7.2, E8.3 | Decided (sim) | 2026-09-30 |
| D2 | Link lengths / mounting | L1 0.12 m, L2 0.14 m; shoulders x=+0.10, y=+-0.06, z=0.175 m | Sweep of 5,000 designs + tolerance study | E3.1, E6.1 | Decided (sim) | 2026-09-30 |
| D3 | Motors | Yaw STS3250, shoulder STS3250, elbow STS3215, wrist roll STS3215 | Torque calc x 1.5 on continuous rating; datasheets | E4 loop, E7.2 | Decided (sim) | 2026-09-30 |
| D4 | Motor placement | All at the joints | Shoulder torque -4% (elbow moved) not worth +60 g; fails 15% rule | E5.1 | Decided (sim) | 2026-09-30 |
| D5 | DOF | 4 per arm: yaw, pitch, pitch, wrist roll + passive pad (no gripper) | Tolerance study: 100% at +-5 cm/+-12 deg vs 53-65% for gripper/no-roll layouts | E6.1, E7.2 | Decided (sim); needs guide's OK since "4 DOF incl. gripper" was the assumption | 2026-09-30 |
| D6 | Simulator for design loop | Python + MuJoCo (+ analytic model) | Free, scriptable, contact physics | sim/ | Decided | 2026-09-30 |
| D7 | Task | Floor pick, both arms squeeze-lift one object | User decision | scope.md | Decided | 2026-09-30 |
| D8 | Grasp strategy | Side squeeze with pads, force from yaw joints (not top pinch with grippers) | Lighter (0.40 vs 0.42-0.49 kg) and far more tolerant | E6.1 | Decided (sim) | 2026-09-30 |
| D9 | Link material | 20x20x1.5 mm aluminium tube | Deflection 0.07 mm vs 1.3 mm for PLA, same mass | Calculation | Decided | 2026-09-30 |
| D10 | Equipment layout | On-board Pi 5 (or Jetson) + RPLIDAR C1 + RealSense D435, heavy parts at the rear; no laptop | Real parts 0.75 kg -> tip limit 1.40 kg, 51% of budget; a laptop takes the budget to 95% | E2.3, E8.3 | Decided | 2026-09-30 |
| D11 | Base stopping accuracy required | +-5 cm, +-12 deg at the grasp spot (Nav2 default 0.25 m / 0.25 rad is too loose -> camera fine-approach) | Tolerance study; SLAM alone 7-22 cm (Thakur 2020), camera approach 2-9 cm / <1 deg (Meng 2024) | E6.1, literature 29-31 | Requirement: SLAM to ~50 cm, then camera-guided final approach | 2026-09-30 |
| D12 | Servo power | Separate 12 V supply for the servos (or yaw torque capped); do not rely on the Kobuki 12 V / 5 A port alone | Estimated 4.0-5.8 A holding, 4.4-6.3 A lifting | E8.2 | Decided (sim estimate; measure on hardware) | 2026-09-30 |
| D13 | Pad friction | Keep 0.5 as the design value | Published rubber-cardboard 0.5-0.8; design holds with SF 1.5 across that range; min 0.34 with no margin | E8.1, literature 32 | Decided (confirm with tilt test) | 2026-09-30 |
| D14 | Role of the GitHub repo (earlier 7-DOF project) | Reference only: keep the 4-DOF floor-box design; reuse its navigation/camera code and lessons in the SLAM phase | Jayanth's choice; repo's 7-DOF case applies to flipping objects, which our task never does | repo_review.md | Decided | 2026-10-02 |
| D15 | Project direction | Follow the teammate's 7-DOF approach (repo JayanthMalladi/btp-kobuko-dual-arm): two 7-DOF arms + grippers/suction that stand objects upright, ROS 2 + Gazebo. Supersedes D14. Our 4-DOF study stays as background and as the source of the hardware checks (caster geometry, payload, shoulder torque) | Jayanth's choice after the comparison doc | design comparison doc | Decided | 2026-10-05 |

## Assumptions behind these decisions (revisit if they change)
- Pad friction coefficient 0.5 (low end of the published 0.5-0.8 range; not measured). Safety factor 1.5 on continuous torque ratings.
- Equipment 0.75 kg from real parts (E8.3); plate, wiring and mast masses are estimates. Link 0.30 kg/m, bracket 15 g, pad 20 g (estimates).
- Object set: boxes 6-18 cm wide, 5-15 cm tall, 0.5 kg, on the floor.

## Superseded hypotheses
- H1 (pads may free the gripper DOF for a wrist): **confirmed** by E6.1 -> became D5.
- H2 (forward tip-over is the key stability case): **confirmed**; but grip slip (1.1 kg) binds before tip-over (1.65 kg).
- Plan's placeholder "safety factor 2 on rated torque": replaced by 1.5 on continuous rating, since continuous ratings are already 20-33% of stall.
