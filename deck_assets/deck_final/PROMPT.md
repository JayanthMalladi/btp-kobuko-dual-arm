# Task: build the final 5 Dec presentation deck (design direction A) as one HTML file

Jayanth chose design direction A. You (Hermes) design and build the whole deck. Write files ONLY inside D:\btp-workspace\deck\final\. Do not edit any report, script, figure, animation or experiment file elsewhere. Do not start Gazebo/MuJoCo or any experiment. Do not git push. (Ignore D:\btp-workspace\deck\deck_A\ — an earlier, cancelled attempt from the wrong source.)

## Inputs (all already copied into this folder)
- CONTENT, the single source of truth: D:\btp-workspace\deck\final\DECK_CONTENT_2026-12-05.md. Use its slide order, wording and numbers exactly. Add no other numbers. Never use the banned items listed on its line 4.
- VISUAL REFERENCE: D:\btp-workspace\deck\final\mockup_A\ (A_title.html, A_slide07.html, A_slide10.html, A_NOTES.md, A_*.png). Keep this look: Book Antiqua (fallback "Palatino Linotype", Georgia, serif), warm off-white #f6f3ec, ink #212121, navy #1f4e79 headings, grey #555 secondary, thin rules, thesis-style centred title slide, small "logo" box top right, footer with short source label + slide number.
- DESIGN RULES: read C:\Users\Jayanth\.claude\skills\unslop\SKILL.md and its references\signs.md and follow them. No gradients, glows, decorative shadows, purple, emoji, gradient text, uppercase/small-caps letter-spaced labels, pill badges, blobs, icon soup, card grids. Formal and academic for an IIT Patna faculty panel; must not look AI-generated or like a startup pitch.
- ASSETS (use these relative paths from the HTML file):
  - assets/figs/*.png — report charts and stills (white background, use as-is): tasks.png, p_coverage.png, p_mass.png, p_com.png, p_tip.png, p_gear.png, shoulder45.png, p_cycloid.png, p_grip.png, p_spm.png.
  - assets/video/gazebo_exph_cap.mp4 (EXP-H cap turn), gazebo_expi_drawer.mp4 (EXP-I drawer, 113.7 of 117 mm), gazebo_shoulder_4p5Nm.mp4 (4.5 N m hold). The two EXP videos have a text banner at the top: crop it off with CSS (e.g. a wrapper with overflow:hidden and the video shifted up / object-position), do not re-encode.
  - assets/video/anim_V03_elbow_swivel.mp4, anim_V01b_gear_A_assemble.mp4 (play once), anim_V01b_gear_C_weak_point.mp4 (loop), anim_V02_spm_wrist.mp4, anim_V04b_tipping.mp4 (only if readable at slide size; its CoM marker is small), anim_V05_belt_drive.mp4 (backup B2). These are the light-mode renders.

## Slide rules
- One idea, at most one equation, one main visual per slide (slide 4 may show the two task videos side by side).
- Equations as MathML (no CDN, no external JS); font-family "Cambria Math"; single-letter variables italic (mi { text-transform: math-auto }). Check that primes, fractions and square roots render correctly.
- Videos: autoplay muted playsinline loop (gear_A plays once), each with its label underneath: "Gazebo, DART physics" (simulation videos), "Illustration of calculation" (animations), "Calculation" (charts).
- Text >= 24 px for body, >= 18 px for labels/footers, at 1920x1080.
- Red #b2182b ONLY for limits, fail and ruled-out items.
- Footer on content slides: slide number + short source. Correct references: Hertz contact is report Eq. 2.10; the gear is report Section 3.6; the gear table is Table 3.2. For other slides cite the equation numbers given in the content file (Eq. 2.1, 2.2, 2.4, 2.11) and "report" sections only where you are sure; otherwise cite the experiment (EXP-x) named in the content.
- Slide 5: an empty placeholder box labelled "Lab motor photo" (Jayanth adds it).
- Slide 10 ends with "Thank you" (its own closing slide is fine). Backup slides B1-B5 come after Thank you, marked "Backup".

## Output
1. D:\btp-workspace\deck\final\BTP_deck_2026-12-05.html — ONE self-contained HTML file (CSS and JS inline): each slide a 1920x1080 16:9 section scaled to fit the window, one slide visible at a time, Right/Left/Space/PageUp/PageDown and click to move, F key or a double-click for fullscreen, slide number in the footer, works offline. Videos start when their slide becomes visible.
2. D:\btp-workspace\deck\final\NOTES.md — slide list, every asset used per slide, any departure from the content file and why.
3. Check your own work: render every slide at 1920x1080 with Python Playwright (executable_path="C:/Users/Jayanth/AppData/Local/ms-playwright/chromium-1255/chrome-win64/chrome.exe"; jump to each slide, wait ~1.5 s for videos), save shots\sNN.png, look at every shot, and fix overflow, clipping, overlap, low contrast, broken equations, and any number that does not match the content file. Re-shoot after fixes.
When done, print a short summary.
