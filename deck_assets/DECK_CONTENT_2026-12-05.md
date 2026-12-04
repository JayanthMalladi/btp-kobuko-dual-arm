# Deck content for 5 Dec 2026 (source of truth: final report + presentation script)

Talk = 10 slides, under 8 minutes, plus backup slides. Numbers below are audited: use them exactly; add no other numbers.
Never use: 333 g, 11.71 kg, -16.4 -> +12.2 mm, 5.39 / 23.68 N m, 0.12-0.43 kg, 91 C, "metal pins", 3.74 N m, 27 N m, 82.7 MPa, 419.6 / 88.3 MPa, "10 days".
Report figures are in deck_assets/report_figs/ (white background, use as-is). Animations are in D:\btp-workspace\visuals\ (use the *_light versions if they exist, else the dark ones). Gazebo videos as listed in deck_assets/2026-12-04/MANIFEST.md.
Labels under visuals: "Gazebo, DART physics" (simulation video), "Illustration of calculation" (animation), "Calculation" (chart).

1. Title and goal
   Title: Design study of a two-armed robot on a Kobuki base. Sree Jayanth Malladi (2301ME48), Dev Vrath Tewatia (2301ME16). Guide: Dr. Atul Thakur. Department of Mechanical Engineering, IIT Patna. 5 December 2026.
   Line: Two arms on a Kobuki: open a bottle cap and pull a drawer. 0.5 kg payload, base rated 5 kg, lab parts only.
   Visual: report_figs/tasks.png (robot at bottle cap | robot at drawer), label "Gazebo, DART physics".
2. What we did
   25 experiments on six research questions. Pass rule fixed before each run; no applied forces or fake welds in simulation; every result checked a second way.
   Table (question | verdict): RQ1 6-DOF or 7-DOF? | trade-off. RQ2 Can two arms do the tasks in physics? | observed, design phase. RQ3 Which actuators, and where? | over the base rating. RQ4 Can the Kobuki carry the robot? | tips. RQ5 Can a printed cycloidal gear drive the shoulder? | proposed after a bench test. RQ6 Can a spherical parallel wrist reduce mass? | feasible on paper.
3. RQ1: 6-DOF or 7-DOF?
   Eq (report 2.1): C = N_feasible / N_tested x 100%.
   Cap task: 6-DOF 40.74% vs 7-DOF 35.80%. Drawer: 6-DOF covers 80.95% of the 7-DOF region. But 6-DOF links hit the robot's own base and mast by 42-52 mm; 0 of 54 geometries passed.
   Verdict: trade-off: 6-DOF only for a workspace laid out for it; 7-DOF for a general workspace.
   Visuals: report_figs/p_coverage.png + V03_elbow_swivel (loop).
4. RQ2: the tasks in physics
   Eq (2.2): tau_cap = 2 mu F r_c.
   Cap turned +415 to +419 deg, bottle tilt <= 0.69 deg. 6 N hand: 0.185 N m in Gazebo vs 0.2 N m a real cap needs. Drawer: 113.7 of 117 mm.
   Visuals: EXP-H cap-turn video (exph_w1_seq_tipfix_v2.mp4) and EXP-I drawer video (expi_i2_run2.mp4), crop off the top text banner.
5. RQ3: which actuators, and where?
   Eq (2.4): tau = g sum(m_i x_i).
   Lab motors unbranded; reverse image search identified NEMA 23 (Accu NEMA23-56-3-1.8). Shoulder needs 5.89 N m with 15:1, so NEMA 23 at the shoulder; NEMA 17 at the other joints (they need much less torque). Actuators 6.94 kg vs 5 kg rating; whole robot 13.31 kg. Motors moved to the mast with belts: 11.55 kg on board.
   Visuals: report_figs/p_mass.png; placeholder box "Lab motor photo" (Jayanth adds it).
6. RQ4: can the Kobuki carry it?
   Eq (2.11): s = x_e - sum(m_i x_i) / sum(m_i).
   Worst tip margins over 152 poses: V0 -53, V1 -33, V2 -8, V3 -19 mm. Motors on mast: CoM 188.9 -> 179.7 mm vs the 150 mm edge: tips even at rest. Wider deck works (+57.5 mm) but needs a base rated >= 30 kg. Direction (with M.Tech mentor): stationary base.
   Visuals: report_figs/p_com.png and p_tip.png. V04b tipping only if the light version is readable.
7. RQ5: the printed cycloidal gear
   Eq (report 2.10, Hertz contact): p_max = sqrt( F E' / (pi L R') ).
   Limit = PLA disc lobe against a steel ring pin (about 25 MPa allowable). PLA 2x8 mm: 4.52 N m ideal, about 1.1 N m with print clearances, vs 7.7 N m needed (3.85 N m with no margin). ABS 2x16 mm: 13.52 / 3.16 N m. Proposal: ABS 2x16 mm, only after a physical bench test.
   Visuals: V01b gear_A_assemble_spin (play once) then gear_C_weak_point_loop (loop); report_figs/p_gear.png.
8. RQ5: shoulder hold in Gazebo
   Torque cap set to each gear option, 0.5 kg: 1.1 N m sags 17 deg at the limit; 4.5 N m holds with almost no margin; 13.5 N m holds. A 12 N m check first confirmed the controller holds.
   Visual: 4.5 N m hold video (exp-videos-v2-2026-12-04/runs/mgA_v2/video/rec.mp4) or report_figs/shoulder45.png. Caption: "Shoulder torque limited to 4.5 N m (PLA, ideal fit), 0.5 kg payload. Gazebo, DART physics."
9. RQ6: spherical parallel wrist
   Suggested by our M.Tech mentor (Walia et al. 2025). Published SPM reaches about +/-75 deg: cap grip inside the cone, 90 deg side grip outside. Hybrid (one serial pitch + SPM) reaches both and saves 270-290 g; cap tool aimed within 0.39 deg in Gazebo; side grip stalls in simulation. Energy saving is the motivation, not measured.
   Visual: V02_spm_wrist (loop).
10. What's ruled out, what's next
   Ruled out: NEMA 23 at every joint; current 6-DOF layouts on this base; counterweight fixes; PLA 2x8 mm shoulder gear.
   Worth building: 7-DOF or a task-specific 6-DOF layout; base-mounted belt actuation; ABS 2x16 mm gear after a bench test; a stationary base (or a base rated >= 30 kg); the hybrid SPM wrist.
   Next step: bench-test one printed gear stage.
   End with "Thank you".

Backup slides (after Thank you): B1 cycloidal profile (report_figs/p_cycloid.png, 30 lobes, 31 ring pins, e = 1.1 mm); B2 belt drive (V05_belt_drive; F = tau / r_p; 169 N at 3.41 N m; belt selector EXP-K planned, not run); B3 grip and drawer (report_figs/p_grip.png; F_pull = 2 mu (F_L + F_R), about 22 N at mu = 1.5); B4 SPM cone (report_figs/p_spm.png); B5 what independent checks caught (rejected passes that used applied forces; cap-angle formula error; gear limit traced from the pins to the PLA lobe; belt torque readings were artefacts of an unsettled arm).
