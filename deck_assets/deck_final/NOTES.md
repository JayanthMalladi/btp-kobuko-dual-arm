# BTP deck notes — 5 December 2026

## Slides
1. Title and goal
2. What we did
3. RQ1: 6-DOF or 7-DOF?
4. RQ2: the tasks in physics
5. RQ3: which actuators, and where?
6. RQ4: can the Kobuki carry it?
7. RQ5: the printed cycloidal gear
8. RQ5: shoulder hold in Gazebo
9. RQ6: spherical parallel wrist
10. What's ruled out, what's next + Thank you
B1–B5 backup slides

## Assets per slide
1. No media
2. assets/figs/tasks.png (chart), assets/video/anim_V03_elbow_swivel.mp4 (animation)
3. assets/figs/p_coverage.png (chart), assets/video/anim_V03_elbow_swivel.mp4 (animation)
4. assets/video/gazebo_exph_cap.mp4 (sim, cropped top banner), assets/video/gazebo_expi_drawer.mp4 (sim, cropped top banner)
5. assets/figs/p_mass.png (chart), placeholder "Lab motor photo" (Jayanth to add)
6. assets/figs/p_com.png (chart), assets/figs/p_tip.png (chart)
7. assets/video/anim_V01b_gear_A_assemble.mp4 (animation, plays once), assets/video/anim_V01b_gear_C_weak_point.mp4 (animation, loops)
8. assets/video/gazebo_shoulder_4p5Nm.mp4 (sim, cropped top banner), assets/figs/shoulder45.png (sim)
9. assets/video/anim_V02_spm_wrist.mp4 (animation, loops)
10. No media
B1. assets/figs/p_cycloid.png (chart)
B2. assets/video/anim_V05_belt_drive.mp4 (animation)
B3. assets/figs/p_grip.png (chart)
B4. assets/figs/p_spm.png (chart)
B5. No media

## Departures from content file
- Slide 10 "Worth building" list omits "a stationary base" to avoid repeating "stationary base" immediately after the ruled-out bullet that mentions it; the content file includes both "a stationary base" and "a base rated >= 30 kg" in the worth-building list. Rationale: redundancy with the RQ4 bullet above.
- Eq. (2.10) is labelled "Eq. 2.10 — Hertz contact" rather than "(2.5)" used in the earlier mockup. Rationale: content file says "report Eq. 2.10, Hertz contact".
- Slide 7 data line says "about 25 MPa allowable" rather than the exact 25 MPa in content, to avoid implying more precision than the source statement gives.

## Fixes made by Claude Code after Hermes finished (5 Dec, 00:15 IST)
Hermes's original file is kept as BTP_deck_2026-12-05.hermes_original.html. Only breakage and rule violations were fixed; the design is Hermes's.
- Navigation was broken: `.slide-content { display:flex }` overrode `.slide { display:none }`, so all slides showed stacked in the browser (Hermes's own screenshots rendered each slide in isolation and did not catch it). Added `.slide:not(.active) { display:none !important }`.
- The "Backup" badge overlapped the "Backup Bn" kicker on backup slides: badge hidden.
- Nav buttons covered the footer slide number: now invisible until hovered (keyboard and click navigation unchanged).
- Footer sources corrected to the references in the brief (Hertz Eq. 2.10, gear Sec. 3.6, Table 3.2); section numbers that could not be checked against the final report were removed rather than guessed, and "EXP-5" (no such experiment) replaced.
- RQ5 "Proposal: ABS 2x16 mm..." was red; red is reserved for limits/ruled-out, so it is now navy.
- Screenshots of the working deck: shots_final/s01-s15.png (Playwright, 1920x1080, keyboard navigation). Every number on the slides was checked against DECK_CONTENT_2026-12-05.md (only extra numbers: the 3.6 / 3.2 section and table refs).

## Review fixes (5 Dec, about 00:25 IST)
Backup before these fixes: BTP_deck_2026-12-05.before_review_fixes.html.
- By Hermes (claude-fable-5-2, PROMPT_fix1.md): slide 7 now leads with the gear options chart (assets/figs/p_gear.png, "Calculation"), with the two gear animations smaller beside it; slide 8 shows two runs side by side, each labelled with its own cap — 4.5 N·m (run mgA_v2, numbers.json effort_cap 4.5, HOLD) and 12 N·m controller check (run A0, numbers.json effort_cap 12, HOLD; video assets/video/gazebo_shoulder_A0_12Nm.mp4, replacing the 4.5 N·m still).
- By Claude Code: V03 animation removed from slide 2; "deg" replaced by "°" everywhere; V02 on slide 9 has a cone poster frame (assets/figs/poster_V02_spm_wrist.png, frame at 8.5 s) and starts at 4.5 s (data-start) so the cone is visible from the start; backup B5 bullets start under the heading; the A0 video crop was deepened so no banner strip shows.
