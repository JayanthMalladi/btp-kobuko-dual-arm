# Deck design-language mockups (4 Dec 2026)

Three directions, the same three slides each (title, slide 7 "RQ5: the printed cycloidal gear", slide 10 "What's ruled out, what's next"). Files: X_title / X_slide07 / X_slide10 (.html source and 1920x1080 .png), X_overview.png (the three slides side by side), X_NOTES.md (Hermes's design notes).

- A, academic serif: Book Antiqua (Palatino Linotype, Georgia fallback); warm off-white #f6f3ec, ink #212121, navy #1f4e79 headings, red #b2182b only for the limit line and the "Ruled out" heading.
- B, engineering drawing: Segoe UI for text, Consolas for title-block and zone markings; sheet #f4f4f1 inside a double border with A-J / 1-5 zones and a title block; navy #1f4e79, red #b2182b only for ruled-out/limit.
- C, minimal grotesk: Bahnschrift headings and text (Segoe UI fallback); neutral #f6f5f4, one accent navy #1f4e79 (top rule, headings), red #b2182b only for limit/ruled-out.

All fonts named above are installed with Windows on this PC, so the venue laptop shows the same type. Placeholder boxes only: no animation or video frames.

How they were made: drafted by Hermes (btp-revised profile, claude-fable-5-2, reasoning high) from D:\btp-workspace\deck\design_mockups\PROMPT.md, with the unslop skill's rules. Claude Code then fixed, and re-shot with Playwright/Chromium headless at 1920x1080:
- the equation (a stray extra "p" in A, ASCII primes and wrong spacing in all three) — now p_max = sqrt(F E' / (pi L R')) in MathML, Cambria Math, italic variables;
- uppercase / small-caps letter-spaced labels (an unslop ban) changed to sentence case;
- font sizes below 18 px raised to 18 px (13 px minimum for B's drawing markings);
- A slide 10 list items spread across the column height, now top-aligned;
- C's logo box overlapped the top rule, moved below it;
- fonts: Hermes specified Source Serif / IBM Plex, which are not installed here (they fell back to Georgia / Segoe UI), so each direction now names installed fonts directly.
Hermes's original HTML is kept on the PC at D:\btp-workspace\deck\design_mockups\hermes_original\.
