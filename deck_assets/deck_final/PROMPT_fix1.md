# Review fixes for the deck (two items for you, Hermes)

Edit ONLY D:\btp-workspace\deck\final\BTP_deck_2026-12-05.html (a backup already exists). Keep the existing design language (direction A) and all other slides unchanged. Do not touch other files outside D:\btp-workspace\deck\final\. Do not start any simulation. Do not git push.

1. Slide 7 (RQ5, the printed cycloidal gear): add the gear options chart assets/figs/p_gear.png as the MAIN evidence, labelled "Calculation" underneath. Keep the two animations (assets/video/anim_V01b_gear_A_assemble.mp4 and anim_V01b_gear_C_weak_point.mp4, label "Illustration of calculation") but make them smaller, e.g. side by side as a secondary column, so the chart, both animations, the equation and the text all fit in 1920x1080 without overflow or clipping. The chart must be the largest visual on the slide.

2. Slide 8 (shoulder hold in Gazebo): replace the right-hand still image (assets/figs/shoulder45.png, which is the same 4.5 N m run as the left video) with the 12 N m controller-check video assets/video/gazebo_shoulder_A0_12Nm.mp4 (autoplay muted loop playsinline; it has a two-line grey text banner at the top: crop it off with CSS like the other Gazebo videos, do not re-encode). Label each video with its own run:
   - left, assets/video/gazebo_shoulder_4p5Nm.mp4 (run mgA_v2, numbers.json effort_cap 4.5 N m, payload 0.5 kg, verdict HOLD): "Torque cap 4.5 N·m (PLA, ideal fit), 0.5 kg. Gazebo, DART physics"
   - right, assets/video/gazebo_shoulder_A0_12Nm.mp4 (run A0, numbers.json effort_cap 12 N m, payload 0.5 kg, verdict HOLD): "Torque cap 12 N·m (controller check), 0.5 kg. Gazebo, DART physics"
   Put the 4.5 N m video first/left; it is the main one.

Rules as before: text >= 24 px body, >= 18 px labels; red #b2182b only for limits/ruled out; no new numbers beyond those above and in DECK_CONTENT_2026-12-05.md; MathML equations untouched.
Navigation note: slides are shown one at a time by the .active class; keep the rule `.slide:not(.active) { display: none !important; }`. To check your work, render slides 7 and 8 at 1920x1080 with Python Playwright (executable_path="C:/Users/Jayanth/AppData/Local/ms-playwright/chromium-1255/chrome-win64/chrome.exe"), navigating with ArrowRight presses from slide 1 (wait ~1.5 s per slide), look at the shots, fix overflow, then print a short summary.
